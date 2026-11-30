/**
 * @file hw_audio.hpp
 * @brief Hardware audio I/O using miniaudio
 *
 * Wraps miniaudio device API to connect real soundcard I/O to
 * SoundcardModem's ring buffers. Provides:
 *   - Playback device: reads from TX ring buffer → soundcard output
 *   - Capture device: soundcard input → writes to RX ring buffer
 *   - Device enumeration for GUI device selection
 *
 * Enable with GW_ENABLE_AUDIO in CMake. Without it, this header
 * provides stubs that always return false (loopback-only mode).
 *
 * Thread model: miniaudio callbacks run on dedicated audio threads.
 * They interact with RingBuffer which is lock-free SPSC, so no
 * additional synchronization needed.
 */
#pragma once

#include "types.hpp"
#include "soundcard_modem.hpp"
#include "config_json.hpp"
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace gw {

struct AudioDeviceInfo {
    std::string name;
    uint32_t    id;        ///< position in the enumeration at init() time
    bool        is_default;
    /// The backend's own stable device id, kept as opaque bytes so the
    /// header stays free of miniaudio types. Enumeration order changes
    /// whenever a device is added or removed, so the index alone cannot
    /// identify a device later; this is what a selection is matched on.
    std::vector<uint8_t> raw_id;
};

struct HWAudioConfig {
    uint32_t sample_rate     = 48000;
    uint32_t buffer_frames   = 512;   ///< Per-callback buffer size
    int      playback_device = -1;    ///< -1 = system default
    int      capture_device  = -1;    ///< -1 = system default

    /// Identity of the chosen device per direction: AudioDeviceInfo::raw_id
    /// and name as enumerated when the user chose it. An index is only a
    /// position in ONE enumeration; the next one — every HWAudioDevice
    /// enumerates afresh in init(), and a hot-plug reorders the list — can
    /// hold another card at that position. So when either field is set the
    /// device is looked up by it in a fresh enumeration: the id first, then
    /// the name (the id of a USB device can change when it is plugged into
    /// another port). A name shared by several devices is settled by the
    /// index if the device there has that name, and is otherwise refused as
    /// ambiguous. A selection that matches nothing makes start*() fail
    /// rather than open another device. With both fields empty the index is
    /// used, against this object's own init() enumeration (-1 = the system
    /// default).
    std::vector<uint8_t> playback_raw_id;
    std::string          playback_name;
    std::vector<uint8_t> capture_raw_id;
    std::string          capture_name;

    /// Channel counts to open the duplex device with in startDuplexChannels().
    /// start() ignores them: it keeps its behavior (one capture channel mixed
    /// down, mono duplicated on playback). startDuplexChannels() needs both
    /// between 1 and kMaxDeviceChannels and opens the device with exactly
    /// these counts and no channel conversion, or fails.
    uint16_t capture_channels  = 0;
    uint16_t playback_channels = 0;
};

/// Most channels startDuplexChannels() opens in either direction.
constexpr uint32_t kMaxDeviceChannels = 32;

/** Write whole interleaved frames into `ring`: as many as fit, never a part
 *  of a frame. Returns the frames written; the caller counts the rest
 *  (frames - returned) as dropped. A pure function of the ring's state, so it
 *  runs without a device. Single producer, like RingBuffer itself. */
inline size_t ringWriteWholeFrames(RingBuffer& ring, const float* interleaved,
                                   size_t frames, uint32_t channels) {
    if (channels == 0 || frames == 0) return 0;
    const size_t fit = ring.space() / channels;
    const size_t n = std::min(frames, fit);
    if (n > 0) ring.write(interleaved, n * channels);
    return n;
}

/** Read `frames` whole interleaved frames out of `ring` into `out`; frames
 *  the ring does not hold are filled with zeros, whole. Returns the frames
 *  read from the ring; the caller counts frames - returned as underrun.
 *  Single consumer. */
inline size_t ringReadWholeFrames(RingBuffer& ring, float* out, size_t frames,
                                  uint32_t channels) {
    if (channels == 0 || frames == 0) return 0;
    const size_t have = ring.available() / channels;
    const size_t n = std::min(frames, have);
    if (n > 0) ring.read(out, n * channels);
    if (n < frames) {
        float* z = out + n * channels;
        const size_t count = (frames - n) * channels;
        for (size_t i = 0; i < count; ++i) z[i] = 0.f;
    }
    return n;
}

/** The sample rates of an open audio device. `requested` is what the device
 *  was asked for (HWAudioConfig::sample_rate); `playback` and `capture` are
 *  the rates the device itself runs at (miniaudio's internalSampleRate), 0
 *  for a direction that is not open. When they differ from `requested` the
 *  system (the OS mixer, or miniaudio's resampler) converts the modem signal
 *  on its way to or from the converter. */
struct HWAudioRates {
    uint32_t requested = 0;
    uint32_t playback  = 0;
    uint32_t capture   = 0;
};

enum class RateVerdict {
    Ok,         ///< every open direction runs at the requested rate
    Resampled,  ///< a direction runs at another rate, but the band fits it
    Refuse,     ///< the band does not fit a direction's actual rate
};

struct RateCheck {
    RateVerdict verdict = RateVerdict::Ok;
    std::string message;   ///< empty for Ok
};

/** Decide whether a device that runs at `rates` can carry a band centred on
 *  `center_hz` and `occupied_bw_hz` wide. The upper band edge, centre plus
 *  half the occupied bandwidth, has to lie below half the rate the device
 *  actually runs at, in each direction that is open; at or above that the
 *  band is lost (or folded back) and the result is Refuse. A pure function:
 *  the read-back of the rates from the device is HWAudioDevice::actualRates(),
 *  and cannot be exercised without hardware. A non-zero `predicted_playback`
 *  or `predicted_capture` is the rate that direction was announced to run at
 *  (DeviceRateChoice::playback_resampled_from / capture_resampled_from): a
 *  direction that runs at exactly that rate gives no Resampled sentence, any
 *  other resampled direction still does. */
inline RateCheck checkDeviceRates(const HWAudioRates& rates, double center_hz,
                                  double occupied_bw_hz,
                                  uint32_t predicted_playback = 0,
                                  uint32_t predicted_capture = 0) {
    RateCheck out;
    const double upper = center_hz + 0.5 * occupied_bw_hz;
    char buf[640];
    struct Dir { const char* name; uint32_t actual; };
    const Dir dirs[] = { {"playback", rates.playback}, {"capture", rates.capture} };

    for (const Dir& d : dirs) {
        if (d.actual == 0) continue;
        if (upper >= 0.5 * static_cast<double>(d.actual)) {
            std::snprintf(buf, sizeof(buf),
                "The %s device runs at %u Hz, not the %u Hz requested, and "
                "cannot carry the signal band: it reaches %.0f Hz (carrier "
                "%.0f Hz plus half of %.0f Hz) and a device at %u Hz carries "
                "only below %.0f Hz. The radio audio is not started. Choose a "
                "device that runs at %u Hz, or lower the carrier frequency or "
                "the bandwidth.",
                d.name, static_cast<unsigned>(d.actual),
                static_cast<unsigned>(rates.requested), upper, center_hz,
                occupied_bw_hz, static_cast<unsigned>(d.actual),
                0.5 * static_cast<double>(d.actual),
                static_cast<unsigned>(rates.requested));
            out.verdict = RateVerdict::Refuse;
            out.message = buf;
            return out;
        }
    }
    const uint32_t predicted[] = { predicted_playback, predicted_capture };
    for (int di = 0; di < 2; ++di) {
        const Dir& d = dirs[di];
        if (d.actual == 0 || d.actual == rates.requested) continue;
        // A direction the automatic rate said would be resampled, and that
        // runs at exactly the rate it was said to run at, is not news.
        if (predicted[di] != 0 && d.actual == predicted[di]) continue;
        std::snprintf(buf, sizeof(buf),
            "The %s device runs at %u Hz, not the %u Hz requested: the system "
            "is resampling the modem signal. The band (up to %.0f Hz) fits "
            "below %.0f Hz, but the converter adds its own filter and delay, "
            "and its quality is not under the modem's control.",
            d.name, static_cast<unsigned>(d.actual),
            static_cast<unsigned>(rates.requested), upper,
            0.5 * static_cast<double>(d.actual));
        out.verdict = RateVerdict::Resampled;
        if (!out.message.empty()) out.message += ' ';
        out.message += buf;
    }
    return out;
}

/** The result of resolveAutomaticDeviceRate(). */
struct DeviceRateChoice {
    uint32_t    rate = 0;      ///< the rate to open both directions at, 0 when there is none
    std::string message;       ///< empty when rate is not 0, else what to do
    /// Non-zero: that direction's device lists no rate equal to `rate`, so the
    /// audio backend resamples it between `rate` and the value given (the
    /// highest rate that device lists). Both are 0 when nothing is resampled.
    uint32_t    playback_resampled_from = 0;
    uint32_t    capture_resampled_from  = 0;
    /// One sentence naming the device direction that is resampled, from which
    /// rate to which; empty when nothing is resampled.
    std::string resample_notice;
};

/** The same check with the prediction taken from the automatic rate's choice,
 *  so that only the resampling that was announced is quiet. */
inline RateCheck checkDeviceRates(const HWAudioRates& rates, double center_hz,
                                  double occupied_bw_hz,
                                  const DeviceRateChoice& predicted) {
    return checkDeviceRates(rates, center_hz, occupied_bw_hz,
                            predicted.playback_resampled_from,
                            predicted.capture_resampled_from);
}

/** The automatic device rate. The one place that decides it. It is chosen
 *  among the rates the program supports (supportedSampleRates(): 48000 Hz and
 *  up), from the two lists of rates the devices report:
 *    1. the highest supported rate that both the playback and the capture
 *       device list; nothing is resampled;
 *    2. otherwise the higher of the two directions' highest rates, the other
 *       direction being resampled by the audio backend; when that rate is a
 *       supported one it is the choice;
 *    3. when it is not (44100, 88200, 176400 and the like), the lowest
 *       supported rate at or above it (48000, 96000, 192000), and every
 *       direction that lists no such rate is resampled by the audio backend;
 *    4. a direction whose list is empty is one the device did not describe; it
 *       does not limit the choice (the same convention as
 *       HWAudioDevice::supportedSampleRates());
 *    5. when neither direction lists a rate, rate is 0 and message says what
 *       to do.
 *  playback_resampled_from / capture_resampled_from carry the highest rate the
 *  resampled direction's device lists, and resample_notice says it in one
 *  sentence with both figures.
 *  `below`, when not 0, takes only rates under it into account: the choice
 *  after a rate that would not open. A pure function of the lists (order,
 *  duplicates, and zero entries do not matter), so it runs without a device.
 *  The rate the device then really runs at is read back after it opens
 *  (HWAudioDevice::actualRates(), checkDeviceRates()). */
inline DeviceRateChoice resolveAutomaticDeviceRate(
        const std::vector<uint32_t>& playback_rates,
        const std::vector<uint32_t>& capture_rates,
        uint32_t below = 0) {
    DeviceRateChoice out;
    auto usable = [below](const std::vector<uint32_t>& v) {
        std::vector<uint32_t> r;
        for (uint32_t x : v)
            if (x != 0 && (below == 0 || x < below)) r.push_back(x);
        return r;
    };
    auto highest = [](const std::vector<uint32_t>& v) {
        uint32_t best = 0;
        for (uint32_t r : v) best = std::max(best, r);
        return best;
    };
    auto has = [](const std::vector<uint32_t>& v, uint32_t x) {
        return std::find(v.begin(), v.end(), x) != v.end();
    };
    const std::vector<uint32_t> pb  = usable(playback_rates);
    const std::vector<uint32_t> cap = usable(capture_rates);
    const uint32_t pb_top  = highest(pb);
    const uint32_t cap_top = highest(cap);
    char buf[640];
    if (pb_top == 0 && cap_top == 0) {
        if (below != 0) {
            std::snprintf(buf, sizeof(buf),
                "The devices list no sample rate below %u Hz, so no lower "
                "automatic rate can be tried. Pick another device pair or a "
                "rate by hand.", static_cast<unsigned>(below));
            out.message = buf;
            return out;
        }
        out.message = "Neither the playback nor the capture device reports a "
                      "sample rate, so no automatic rate can be chosen. "
                      "Reconnect the devices, pick another device pair, or pick "
                      "a rate by hand.";
        return out;
    }

    // 1. The highest supported rate both directions list (an empty direction
    //    does not limit the other).
    for (uint32_t r : supportedSampleRates()) {
        if ((pb.empty() || has(pb, r)) && (cap.empty() || has(cap, r)))
            out.rate = std::max(out.rate, r);
    }
    if (out.rate != 0) return out;

    // 2. No supported rate in common: start from the highest rate on offer.
    uint32_t top = 0;
    for (uint32_t r : pb) if (has(cap, r)) top = std::max(top, r);
    if (top == 0) top = std::max(pb_top, cap_top);
    uint32_t target = top;
    const bool top_supported = isSupportedSampleRate(top);
    if (!top_supported) {
        // 3. The lowest supported rate at or above it (the highest supported
        //    one when the devices run faster than any the program offers).
        target = 0;
        for (uint32_t r : supportedSampleRates()) {
            if (r >= top) { target = r; break; }
        }
        if (target == 0) target = supportedSampleRates().back();
        if (below != 0 && target >= below) {
            std::snprintf(buf, sizeof(buf),
                "The devices list no supported sample rate below %u Hz (they "
                "run at %u Hz at most), so no lower automatic rate can be "
                "tried. Pick another device pair or a rate by hand.",
                static_cast<unsigned>(below), static_cast<unsigned>(top));
            out.message = buf;
            return out;
        }
    }
    out.rate = target;
    const bool pb_resampled  = !pb.empty()  && !has(pb, target);
    const bool cap_resampled = !cap.empty() && !has(cap, target);
    if (pb_resampled)  out.playback_resampled_from = pb_top;
    if (cap_resampled) out.capture_resampled_from  = cap_top;
    if (!pb_resampled && !cap_resampled) return out;

    if (top_supported) {
        const bool playback_lower = pb_resampled;
        const uint32_t from = playback_lower ? pb_top : cap_top;
        std::snprintf(buf, sizeof(buf),
            "The playback and capture devices share no sample rate. Both are "
            "opened at %u Hz; the %s device runs at %u Hz at most, so the "
            "audio system resamples it between %u Hz and %u Hz.",
            static_cast<unsigned>(out.rate), playback_lower ? "playback" : "capture",
            static_cast<unsigned>(from), static_cast<unsigned>(from),
            static_cast<unsigned>(out.rate));
    } else {
        std::string who;
        std::string span;
        char part[160];
        if (pb_resampled) {
            std::snprintf(part, sizeof(part), "the playback device (%u Hz)",
                          static_cast<unsigned>(pb_top));
            who += part;
            std::snprintf(part, sizeof(part), "playback between %u Hz and %u Hz",
                          static_cast<unsigned>(pb_top),
                          static_cast<unsigned>(out.rate));
            span += part;
        }
        if (cap_resampled) {
            std::snprintf(part, sizeof(part), "the capture device (%u Hz)",
                          static_cast<unsigned>(cap_top));
            if (!who.empty())  who += " and ";
            who += part;
            std::snprintf(part, sizeof(part), "capture between %u Hz and %u Hz",
                          static_cast<unsigned>(cap_top),
                          static_cast<unsigned>(out.rate));
            if (!span.empty()) span += " and ";
            span += part;
        }
        std::snprintf(buf, sizeof(buf),
            "The program works only at %u Hz and above, and nothing higher "
            "is listed for %s. Both devices are opened at %u Hz and the "
            "audio system resamples %s.",
            static_cast<unsigned>(supportedSampleRates()[0]),
            who.c_str(),
            static_cast<unsigned>(out.rate), span.c_str());
    }
    out.resample_notice = buf;
    return out;
}

#ifdef GW_ENABLE_AUDIO

// Note: miniaudio's ma_device/ma_context are global-scope C structs. We
// don't forward-declare them here because doing so inside `namespace gw`
// would create incompatible `gw::ma_context` shadows that conflict with
// the real ones at link/use time. The pimpl `Impl` lives in hw_audio.cpp
// and references the global types directly via `::ma_context`.

class HWAudioDevice {
public:
    HWAudioDevice();
    ~HWAudioDevice();

    // Non-copyable
    HWAudioDevice(const HWAudioDevice&) = delete;
    HWAudioDevice& operator=(const HWAudioDevice&) = delete;

    /** Initialize audio context and enumerate devices */
    bool init();

    /** Start playback + capture connected to the modem's ring buffers.
     *  @param tx_ring  Ring buffer to read TX samples from (modem writes, soundcard reads)
     *  @param rx_ring  Ring buffer to write RX samples to (soundcard writes, modem reads)
     */
    bool start(RingBuffer& tx_ring, RingBuffer& rx_ring,
               const HWAudioConfig& cfg = HWAudioConfig());

    /** Start a PLAYBACK-ONLY device fed by `playback_ring`. Use this for the
     *  monitor channel that plays decoded RX audio out the system speakers
     *  even when the modem TX/RX path is purely software-loopback. */
    bool startPlaybackOnly(RingBuffer& playback_ring,
                           const HWAudioConfig& cfg = HWAudioConfig());

    /** Start a PLAYBACK-ONLY device with per-channel routing. Each entry in
     *  `channel_rings` feeds one output channel (channel `i` ← rings[i]).
     *  Null entries produce silence on that channel. The device is opened
     *  with `channel_rings.size()` channels and falls back to fewer if the
     *  OS refuses; surplus stream rings then wrap with modulo so they still
     *  produce audible mixed output (rather than silently dropping).
     *
     *  Use this to route per-stream decoded audio to distinct channels of a
     *  multi-channel virtual audio cable (VAC, VoiceMeeter) or to L/R of a
     *  stereo speaker pair. */
    bool startMultiChannelPlayback(const std::vector<RingBuffer*>& channel_rings,
                                   const HWAudioConfig& cfg = HWAudioConfig());

    /** Duplex start with interleaved rings: `playback_ring` holds whole frames
     *  of cfg.playback_channels floats, `capture_ring` receives whole frames of
     *  cfg.capture_channels floats. No mono average, no duplication: the
     *  callback moves whole frames only. A capture frame that does not fit is
     *  dropped whole and counted in captureOverrunFrames() (and once per
     *  callback in captureOverrunEvents()); a playback frame that is not there
     *  is zero-filled whole and counted in playbackUnderrunFrames().
     *
     *  Fails (false, a sentence in lastError()) when a channel count is 0 or
     *  above kMaxDeviceChannels, when the device cannot be opened with exactly
     *  those counts, or when miniaudio would convert between the counts asked
     *  for and the device's own (device.<dir>.converter.hasChannelConverter, or
     *  internalChannels different from channels). There is no fallback to
     *  another count. On Windows shared mode the device runs at the channel
     *  count of its system format, so a card shown with 2 channels there
     *  cannot be opened with 8 until its format is changed in the system's
     *  sound settings. */
    bool startDuplexChannels(RingBuffer& playback_ring, RingBuffer& capture_ring,
                             const HWAudioConfig& cfg);

    /** Capture channels the open device delivers per frame; 0 when not
     *  running. After startDuplexChannels() it equals cfg.capture_channels. */
    uint32_t actualCaptureChannels() const;

    /** "" after a successful start*(); otherwise why the last start failed
     *  (startDuplexChannels() fills it; the other start*() calls only clear
     *  it). */
    const std::string& lastError() const;

    /** For tests: initialize the audio context with miniaudio's null backend
     *  only, so that start*() opens a device that plays to nowhere and
     *  captures silence, and nothing is heard or recorded. */
    bool initNullBackend();

    /** Number of playback channels actually negotiated with the device.
     *  Valid only while running; 0 otherwise. */
    uint32_t actualPlaybackChannels() const;

    /** The rate that was asked for and the rates the open device actually
     *  runs at (see HWAudioRates). Read back from miniaudio after the device
     *  opened; all zero when no device is open. start() asks WASAPI not to
     *  convert the rate itself (wasapi.noAutoConvertSRC), so that a device
     *  whose native rate differs shows that rate here instead of the
     *  requested one; miniaudio then resamples between the two. */
    HWAudioRates actualRates() const;

    /** Start a CAPTURE-ONLY device that writes mic samples into `capture_ring`.
     *  Used when a stream's audio source is set to Microphone — the mic
     *  callback feeds the per-stream input ring directly. */
    bool startCaptureOnly(RingBuffer& capture_ring,
                          const HWAudioConfig& cfg = HWAudioConfig());

    /** Stop audio devices */
    void stop();

    /** Check if devices are running. Returns false if the device stopped
     *  unexpectedly (USB unplug / audio-service restart), detected via the
     *  miniaudio notification callback — this is what drives the engine's
     *  auto-recovery. */
    bool isRunning() const;

    /** Get available playback devices */
    const std::vector<AudioDeviceInfo>& playbackDevices() const { return pb_devices_; }

    /** Get available capture devices */
    const std::vector<AudioDeviceInfo>& captureDevices() const { return cap_devices_; }

    /** Query the supported sample rates of a device. Returns common SRs
     *  the device's native data formats can serve. Empty on error. */
    std::vector<uint32_t> supportedSampleRates(int playback_device,
                                                int capture_device) const;
    /** The same for a selection carrying device identities (see
     *  HWAudioConfig), resolved against a fresh enumeration. */
    std::vector<uint32_t> supportedSampleRates(const HWAudioConfig& sel) const;

    /** The native rates of the selected playback device and of the selected
     *  capture device, each as miniaudio reports them (sorted, no
     *  duplicates; a direction whose device is not found or reports none
     *  gets an empty list). The selection is resolved against a fresh
     *  enumeration like start*(). False when init() has not succeeded or the
     *  device list cannot be read. supportedSampleRates() is built on this. */
    bool nativeRates(const HWAudioConfig& sel, std::vector<uint32_t>& playback,
                     std::vector<uint32_t>& capture) const;

    /** The automatic device rate for a selection: nativeRates() followed by
     *  resolveAutomaticDeviceRate(). rate 0 and a sentence in message when
     *  the lists cannot be read or neither device lists a rate. */
    DeviceRateChoice resolveDeviceRate(const HWAudioConfig& sel,
                                       uint32_t below = 0) const;

    /** The rate the last open was asked for (HWAudioConfig::sample_rate of the
     *  last start*() call), also when that open failed; 0 before any. After a
     *  failed automatic open, resolveDeviceRate(sel, lastRequestedRate())
     *  gives the next rate down. */
    uint32_t lastRequestedRate() const;

    /** How many times the audio system moved a System Default direction to a
     *  new default device while the device was open (a reroute notification),
     *  since this object was made. The channel counts and the rate of the new
     *  device were not checked; a caller that sees this move should rebuild
     *  the audio (a full open runs those checks). */
    uint32_t rerouteCount() const;

    /** Capture frames dropped because the RX ring was full, since the last
     *  resetIoCounters(). A non-zero value means the engine stalled long
     *  enough to lose samples: the hole shifts OFDM symbol timing, so the
     *  synchroniser should be reset deliberately rather than left to drift. */
    uint64_t captureOverrunFrames() const;

    /** Capture callbacks that lost samples to a full RX ring (each one a
     *  separate hole in the stream), since the last resetIoCounters(). */
    uint64_t captureOverrunEvents() const;

    /** Playback frames the callback had to zero-fill because the TX ring
     *  was empty, since the last resetIoCounters(). */
    uint64_t playbackUnderrunFrames() const;

    /** Zero the I/O counters. Every start*() call does this itself before
     *  the device runs, so callers need not (calling it while the device
     *  runs can split an event from its lost samples for one read). */
    void resetIoCounters();

    // Pimpl is public so the file-scope miniaudio data callback (which must
    // sit outside `namespace gw` to match ma_device_data_proc's signature)
    // can access Impl members. The struct definition is private to the cpp.
    struct Impl;

private:
    Impl* impl_ = nullptr;  ///< Pimpl to hide miniaudio types
    bool running_ = false;

    std::vector<AudioDeviceInfo> pb_devices_;
    std::vector<AudioDeviceInfo> cap_devices_;
};

#else // !GW_ENABLE_AUDIO

// Stub when hardware audio is not compiled in
class HWAudioDevice {
public:
    bool init() { return false; }
    bool start(RingBuffer& /*tx*/, RingBuffer& /*rx*/,
               const HWAudioConfig& /*cfg*/ = HWAudioConfig()) { return false; }
    bool startPlaybackOnly(RingBuffer& /*pb*/,
               const HWAudioConfig& /*cfg*/ = HWAudioConfig()) { return false; }
    bool startMultiChannelPlayback(const std::vector<RingBuffer*>& /*rings*/,
               const HWAudioConfig& /*cfg*/ = HWAudioConfig()) { return false; }
    bool startDuplexChannels(RingBuffer& /*playback*/, RingBuffer& /*capture*/,
               const HWAudioConfig& /*cfg*/) {
        error_ = "Hardware audio is not compiled into this build.";
        return false;
    }
    uint32_t actualCaptureChannels() const { return 0; }
    const std::string& lastError() const { return error_; }
    bool initNullBackend() { return false; }
    uint32_t actualPlaybackChannels() const { return 0; }
    HWAudioRates actualRates() const { return HWAudioRates{}; }
    bool startCaptureOnly(RingBuffer& /*cap*/,
               const HWAudioConfig& /*cfg*/ = HWAudioConfig()) { return false; }
    void stop() {}
    bool isRunning() const { return false; }
    const std::vector<AudioDeviceInfo>& playbackDevices() const {
        static std::vector<AudioDeviceInfo> empty;
        return empty;
    }
    const std::vector<AudioDeviceInfo>& captureDevices() const {
        static std::vector<AudioDeviceInfo> empty;
        return empty;
    }
    std::vector<uint32_t> supportedSampleRates(int, int) const {
        return {};
    }
    std::vector<uint32_t> supportedSampleRates(const HWAudioConfig&) const {
        return {};
    }
    bool nativeRates(const HWAudioConfig&, std::vector<uint32_t>& playback,
                     std::vector<uint32_t>& capture) const {
        playback.clear();
        capture.clear();
        return false;
    }
    DeviceRateChoice resolveDeviceRate(const HWAudioConfig&, uint32_t = 0) const {
        DeviceRateChoice c;
        c.message = "Hardware audio is not compiled into this build.";
        return c;
    }
    uint32_t lastRequestedRate() const { return 0; }
    uint32_t rerouteCount() const { return 0; }
    uint64_t captureOverrunFrames() const { return 0; }
    uint64_t captureOverrunEvents() const { return 0; }
    uint64_t playbackUnderrunFrames() const { return 0; }
    void resetIoCounters() {}
private:
    std::string error_;
};

#endif // GW_ENABLE_AUDIO

} // namespace gw
