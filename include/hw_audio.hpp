/**
 * @file hw_audio.hpp
 * @brief Hardware audio I/O: miniaudio, and WASAPI directly on Windows
 *
 * Connects real soundcard I/O to SoundcardModem's ring buffers. The radio
 * path (start(), startDuplexChannels()) is driven directly on WASAPI on
 * Windows: exclusive mode at the highest rate both devices accept, in the
 * driver's native format, with shared mode as a stated fallback. Every other
 * platform, the null backend, the monitor, and the microphone go through the
 * vendored miniaudio device API. Provides:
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
#include "sample_convert.hpp"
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

/// How one direction of the radio path reaches its device.
enum class DeviceStreamMode : uint8_t {
    Shared,     ///< through the system mixer at its format (every platform but WASAPI exclusive)
    Exclusive,  ///< WASAPI exclusive: the driver gets the samples unchanged in a native format
};

/// What the radio-path open (start(), startDuplexChannels()) may do on
/// Windows. Ignored by the library path (other platforms, null backend).
enum class DeviceStreamPolicy : uint8_t {
    ExclusiveOnly,        ///< explicit rate: exclusive at exactly sample_rate in both directions, or fail
    ExclusiveThenShared,  ///< automatic rate from the exclusive lists: a direction whose exclusive
                          ///< open is refused as in use or not allowed opens shared instead
    SharedOnly,           ///< automatic rate with no common exclusive rate: shared in both directions
};

/// One rate and channel count a driver accepts in exclusive mode.
struct DeviceRateCaps {
    uint32_t rate     = 0;
    uint16_t channels = 0;   ///< 0 = any channel count (test lists, capsFromRateLists)
    uint32_t formats  = 0;   ///< formatBit() of every accepted format
};

/// What one direction's device takes. Filled by HWAudioDevice::queryCaps().
struct DeviceDirectionCaps {
    bool     queried           = false;  ///< the device was found and asked
    bool     exclusive_capable = false;  ///< the platform has an exclusive mode (WASAPI)
    std::vector<DeviceRateCaps> exclusive;  ///< sorted by rate, then channels; no duplicates
    uint32_t mix_rate          = 0;      ///< shared-mode rate (WASAPI mix format)
    uint16_t mix_channels      = 0;
    uint16_t device_channels   = 0;      ///< channels of the Windows Sound setting format, 0 unknown
    std::vector<uint32_t> shared_rates;  ///< rates a shared open runs at natively:
                                         ///< WASAPI {mix_rate}; library platforms its native list
    bool     exclusive_refused = false;  ///< WASAPI: exclusive control is turned off for this device or
                                         ///< refused (not a rate problem); only shared mode can open it
    std::string error;                   ///< a sentence when queried is false or the lists are empty
};

/// Which directions HWAudioDevice::queryCaps asks.
enum class CapsAsk : uint8_t { Both, PlaybackOnly, CaptureOnly };

struct DeviceCaps {
    DeviceDirectionCaps playback;
    DeviceDirectionCaps capture;
    /// User-provided on purpose: with it DeviceCaps is not an aggregate, so a
    /// call such as resolveAutomaticDeviceRate({44100}, {44100}, 48000) cannot
    /// bind its braced lists to the DeviceCaps overload and always means the
    /// list wrapper.
    DeviceCaps() {}
};

/// Rates `d` accepts in exclusive mode for a stream of `channels` channels.
/// channels 0 = the mono start() path: a rate counts when the device takes it
/// with 1 channel, 2 channels, or its device_channels. An entry whose channels
/// is 0 takes any count. Sorted, unique.
inline std::vector<uint32_t> exclusiveRatesFor(const DeviceDirectionCaps& d,
                                               uint16_t channels) {
    std::vector<uint32_t> out;
    for (const DeviceRateCaps& e : d.exclusive) {
        if (e.rate == 0) continue;
        bool ok = (e.channels == 0) || (channels != 0 && e.channels == channels);
        if (!ok && channels == 0) {
            ok = e.channels == 1 || e.channels == 2 ||
                 (d.device_channels != 0 && e.channels == d.device_channels);
        }
        if (ok) out.push_back(e.rate);
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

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

    /// Windows radio path only (start(), startDuplexChannels()); see
    /// DeviceStreamPolicy. The library path ignores it. buffer_frames is a
    /// lower bound on the WASAPI path: the period is the larger of it and the
    /// device's default period.
    DeviceStreamPolicy stream_policy = DeviceStreamPolicy::ExclusiveThenShared;
};

/** Add up `count` rings of interleaved L, R frames into `lr`, `frames` frames,
 *  each channel limited to full scale. A ring that has less falls from its last
 *  frame to silence within 5 ms at 48 kHz, also over several calls: a cut in the
 *  middle of a sound is heard as a click. The others are not affected. Each ring
 *  is read from one thread. `scratch` holds 2 * `frames` samples.
 *  Returns the most frames any ring gave. */
inline size_t ringsReadMixedFrames(RingBuffer* const* rings, size_t count,
                                   float* lr, size_t frames, float* scratch) {
    std::fill(lr, lr + 2 * frames, 0.f);
    size_t most = 0;
    for (size_t r = 0; r < count; ++r) {
        if (!rings[r]) continue;
        const size_t whole = std::min(frames, rings[r]->available() / 2);
        const size_t got = whole ? rings[r]->read(scratch, 2 * whole) / 2 : 0;
        for (size_t i = 0; i < 2 * got; ++i) lr[i] += scratch[i];
        most = std::max(most, got);
        constexpr size_t kFall = 240;
        RingBuffer::RunOut& end = rings[r]->run_out;
        if (got > 0) end = {scratch[2 * got - 2], scratch[2 * got - 1], 0};
        for (size_t i = got; i < frames && end.done < kFall; ++i) {
            const float left = 1.f - static_cast<float>(++end.done) / static_cast<float>(kFall);
            lr[2 * i]     += left * end.left;
            lr[2 * i + 1] += left * end.right;
        }
    }
    for (size_t i = 0; i < 2 * frames; ++i) lr[i] = std::clamp(lr[i], -1.f, 1.f);
    return most;
}

/** Put mixed L, R frames on a device of `channels` channels: one channel gets
 *  (L+R)/2, two or more get L and R on the first two and silence on the rest. */
inline void framesToDevice(const float* lr, size_t frames, float* out, uint32_t channels) {
    for (size_t f = 0; f < frames; ++f, out += channels) {
        if (channels == 1) {
            out[0] = 0.5f * (lr[2 * f] + lr[2 * f + 1]);
            continue;
        }
        out[0] = lr[2 * f];
        out[1] = lr[2 * f + 1];
        for (uint32_t ch = 2; ch < channels; ++ch) out[ch] = 0.f;
    }
}

/** What a counter of the device rose by since it stood at `seen`, which takes
 *  the new value. A device sets its counters back to 0 whenever it is asked to
 *  open, also when that fails: a reading below `seen` counts from 0. */
inline uint64_t counterRise(uint64_t now, uint64_t& seen) {
    const uint64_t rise = now < seen ? now : now - seen;
    seen = now;
    return rise;
}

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

/** Put captured frames of `device_channels` into a ring of `ring_channels`
 *  (1 or 2), whole frames only. One ring channel takes the mean of all device
 *  channels; two take device channels 1 and 2, or one channel on both sides.
 *  Returns the frames written. Single producer. */
inline size_t ringWriteCapture(RingBuffer& ring, const float* in, size_t frames,
                               uint32_t device_channels, uint32_t ring_channels) {
    if (device_channels == 0 || ring_channels == 0) return 0;
    if (device_channels == ring_channels)
        return ringWriteWholeFrames(ring, in, frames, ring_channels);
    constexpr size_t SCRATCH = 2048;
    float tmp[SCRATCH * 2];
    const uint32_t out_ch = ring_channels > 1 ? 2u : 1u;
    const float inv = 1.f / static_cast<float>(device_channels);
    size_t done = 0;
    while (done < frames) {
        const size_t take = std::min(frames - done, SCRATCH);
        for (size_t f = 0; f < take; ++f) {
            const float* frame = in + (done + f) * device_channels;
            if (out_ch == 2) {
                tmp[2 * f]     = frame[0];
                tmp[2 * f + 1] = frame[device_channels > 1 ? 1 : 0];
            } else {
                float sum = 0.f;
                for (uint32_t c = 0; c < device_channels; ++c) sum += frame[c];
                tmp[f] = sum * inv;
            }
        }
        const size_t wrote = ringWriteWholeFrames(ring, tmp, take, out_ch);
        done += wrote;
        if (wrote < take) break;
    }
    return done;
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
    DeviceStreamMode   playback_mode   = DeviceStreamMode::Shared;
    DeviceStreamMode   capture_mode    = DeviceStreamMode::Shared;
    DeviceSampleFormat playback_format = DeviceSampleFormat::None;  ///< what the driver gets
    DeviceSampleFormat capture_format  = DeviceSampleFormat::None;
    /// Non-zero: HWAudioDevice::streamNotice() already told the user this
    /// direction runs at this device rate (shared mode with conversion).
    uint32_t playback_announced = 0;
    uint32_t capture_announced  = 0;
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

/** Decide whether a device that runs at `rates` can carry a band centered on
 *  `center_hz` and `occupied_bw_hz` wide. The upper band edge, center plus
 *  half the occupied bandwidth, has to lie below half the rate the device
 *  actually runs at, in each direction that is open; at or above that the
 *  band is lost (or folded back) and the result is Refuse. A pure function:
 *  the read-back of the rates from the device is HWAudioDevice::actualRates(),
 *  and cannot be exercised without hardware. A non-zero `predicted_playback`
 *  or `predicted_capture` is the rate that direction was announced to run at
 *  (DeviceRateChoice::playback_resampled_from / capture_resampled_from): a
 *  direction that runs at exactly that rate gives no Resampled sentence, any
 *  other resampled direction still does. A direction whose actual rate equals
 *  its HWAudioRates::*_announced value is quiet too: the stream notice already
 *  said that direction runs at that device rate. A refusal is never quiet. */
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
        // A direction whose device rate was already announced (shared mode
        // with conversion, told in the stream notice) is not news either.
        const uint32_t announced = di == 0 ? rates.playback_announced
                                           : rates.capture_announced;
        if (announced != 0 && d.actual == announced) continue;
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
    DeviceStreamPolicy policy = DeviceStreamPolicy::SharedOnly;  ///< what to open with
    /// Windows only: one or two sentences when the choice is shared mode,
    /// saying why (no common exclusive rate) and what it costs; empty when
    /// the choice is exclusive or the platform has no exclusive mode.
    std::string shared_notice;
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

/** The rule for lists of rates a shared open runs at natively (the shared
 *  branch of resolveAutomaticDeviceRate()). It is chosen among the rates the
 *  program supports (supportedSampleRates(): 48000 Hz and up), from the two
 *  lists of rates the devices report:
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
 *  sentence with both figures. policy is SharedOnly.
 *  `below`, when not 0, takes only rates under it into account: the choice
 *  after a rate that would not open. A pure function of the lists (order,
 *  duplicates, and zero entries do not matter), so it runs without a device. */
inline DeviceRateChoice resolveSharedDeviceRate(
        const std::vector<uint32_t>& playback_rates,
        const std::vector<uint32_t>& capture_rates,
        uint32_t below = 0) {
    DeviceRateChoice out;
    out.policy = DeviceStreamPolicy::SharedOnly;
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

/** Caps for tests and for the engine's test lists: every listed rate is
 *  accepted in exclusive mode for any channel count (entry channels 0, formats
 *  = formatBit(S24)), mix_rate = the highest listed rate; queried =
 *  !list.empty(); exclusive_capable as given. shared_rates is the whole list
 *  (sorted, unique, no zero), not just the mix rate: the shared branch of the
 *  rule then sees the same lists the exclusive branch does, which is what keeps
 *  every list-based result of the old rule (resolveSharedDeviceRate) intact
 *  when no exclusive rate is common. */
inline DeviceCaps capsFromRateLists(const std::vector<uint32_t>& playback_rates,
                                    const std::vector<uint32_t>& capture_rates,
                                    bool exclusive_capable = true) {
    auto fill = [exclusive_capable](const std::vector<uint32_t>& rates) {
        DeviceDirectionCaps d;
        std::vector<uint32_t> r;
        for (uint32_t x : rates) if (x != 0) r.push_back(x);
        std::sort(r.begin(), r.end());
        r.erase(std::unique(r.begin(), r.end()), r.end());
        d.queried = !rates.empty();
        d.exclusive_capable = exclusive_capable;
        if (!r.empty()) d.mix_rate = r.back();
        if (exclusive_capable) {
            for (uint32_t x : r) {
                DeviceRateCaps e;
                e.rate = x;
                e.channels = 0;
                e.formats = formatBit(DeviceSampleFormat::S24);
                d.exclusive.push_back(e);
            }
        }
        d.shared_rates = r;
        return d;
    };
    DeviceCaps c;
    c.playback = fill(playback_rates);
    c.capture  = fill(capture_rates);
    return c;
}

/** THE automatic device rate. The one place that decides it. pb_channels /
 *  cap_channels are the channel counts the open will ask for; 0 is the mono
 *  start() path. A direction with queried == false does not limit the choice;
 *  when neither is queried the rate is 0 and message says what to do.
 *    1. Exclusive branch, taken when at least one queried direction is
 *       exclusive_capable (WASAPI): the choice is the highest rate in
 *       supportedSampleRates() (under `below` when that is not 0) that every
 *       queried exclusive-capable direction lists in exclusiveRatesFor() for
 *       its channel count. Nothing is resampled, policy is
 *       ExclusiveThenShared, every notice is empty. A queried direction that is
 *       not exclusive-capable beside one that is cannot happen on one platform;
 *       it does not limit this branch.
 *    2. Otherwise the shared branch: resolveSharedDeviceRate() on the two
 *       directions' shared_rates, policy SharedOnly (today's rule on today's
 *       lists, which is all Linux and macOS ever use).
 *    3. A shared branch with an exclusive-capable direction sets shared_notice:
 *       no program rate is exclusive in both directions, so the audio goes
 *       through the Windows engine in shared mode, what that costs, followed by
 *       resample_notice when a direction is converted.
 *  A pure function of the caps, so it runs without a device. The rate the
 *  device then really runs at is read back after it opens
 *  (HWAudioDevice::actualRates(), checkDeviceRates()). */
inline DeviceRateChoice resolveAutomaticDeviceRate(const DeviceCaps& caps,
                                                   uint16_t pb_channels,
                                                   uint16_t cap_channels,
                                                   uint32_t below = 0) {
    const DeviceDirectionCaps* dirs[2] = { &caps.playback, &caps.capture };
    const uint16_t chans[2] = { pb_channels, cap_channels };
    // A direction whose exclusive control is turned off or refused takes no
    // part in the exclusive branch: it can only open shared.
    bool any_exclusive = false, any_refused = false;
    for (const DeviceDirectionCaps* d : dirs) {
        if (d->queried && d->exclusive_capable && d->exclusive_refused) any_refused = true;
        else if (d->queried && d->exclusive_capable) any_exclusive = true;
    }

    if (any_exclusive) {
        DeviceRateChoice out;
        for (uint32_t r : supportedSampleRates()) {
            if (below != 0 && r >= below) continue;
            bool all = true;
            for (int i = 0; i < 2; ++i) {
                if (!dirs[i]->queried || !dirs[i]->exclusive_capable || dirs[i]->exclusive_refused) continue;
                const std::vector<uint32_t> list = exclusiveRatesFor(*dirs[i], chans[i]);
                if (std::find(list.begin(), list.end(), r) == list.end()) { all = false; break; }
            }
            if (all) out.rate = std::max(out.rate, r);
        }
        if (out.rate != 0) {
            out.policy = DeviceStreamPolicy::ExclusiveThenShared;
            return out;
        }
    }

    auto sharedList = [](const DeviceDirectionCaps& d) {
        return d.queried ? d.shared_rates : std::vector<uint32_t>{};
    };
    DeviceRateChoice out = resolveSharedDeviceRate(sharedList(caps.playback),
                                                   sharedList(caps.capture), below);
    out.policy = DeviceStreamPolicy::SharedOnly;
    // A shared open takes the device's mix channel count and no other: a
    // whole-frame request for another count would be refused at the open, so
    // the rule refuses it here, with the same cause.
    if (out.rate != 0) {
        for (int i = 0; i < 2; ++i) {
            const DeviceDirectionCaps& d = *dirs[i];
            if (!d.queried || !d.exclusive_capable || chans[i] == 0 || d.mix_channels == 0 ||
                chans[i] == d.mix_channels)
                continue;
            char buf[512];
            std::snprintf(buf, sizeof(buf),
                "The %s device runs with %u channels in the Windows shared mode, "
                "and the audio system would convert between them and the %u "
                "requested. Set the device's format to %u channels in the "
                "system's sound settings, or choose another device.",
                i == 0 ? "playback" : "capture",
                static_cast<unsigned>(d.mix_channels), static_cast<unsigned>(chans[i]),
                static_cast<unsigned>(chans[i]));
            DeviceRateChoice none;
            none.policy = DeviceStreamPolicy::SharedOnly;
            none.message = buf;
            return none;
        }
    }
    if ((any_exclusive || any_refused) && out.rate != 0) {
        char buf[768];
        if (any_refused) {
            std::snprintf(buf, sizeof(buf),
                "Windows does not allow exclusive control of the %s device, so "
                "the radio audio goes through the Windows audio engine in shared "
                "mode at %u Hz. To use exclusive mode, allow exclusive control "
                "in the device's Advanced properties. The engine mixes and "
                "converts the signal: it is not passed bit for bit, other "
                "programs' sounds can be mixed into the transmit audio, and the "
                "device runs at its shared-mode rate.",
                (caps.playback.queried && caps.playback.exclusive_refused) ? "playback" : "capture",
                static_cast<unsigned>(out.rate));
        } else {
            std::snprintf(buf, sizeof(buf),
                "No sample rate the program runs at (%u Hz and up) is accepted in "
                "exclusive mode by both the playback device and the capture device, "
                "so the radio audio goes through the Windows audio engine in shared "
                "mode at %u Hz. The engine mixes and converts the signal: it is not "
                "passed bit for bit, other programs' sounds can be mixed into the "
                "transmit audio, and the device runs at its shared-mode rate.",
                static_cast<unsigned>(supportedSampleRates()[0]),
                static_cast<unsigned>(out.rate));
        }
        out.shared_notice = buf;
        if (!out.resample_notice.empty()) out.shared_notice += " " + out.resample_notice;
    }
    return out;
}

/** Kept so existing callers compile: the same rule on plain lists of rates,
 *  as resolveAutomaticDeviceRate(capsFromRateLists(pb, cap, true), 0, 0, below). */
inline DeviceRateChoice resolveAutomaticDeviceRate(
        const std::vector<uint32_t>& playback_rates,
        const std::vector<uint32_t>& capture_rates,
        uint32_t below = 0) {
    return resolveAutomaticDeviceRate(capsFromRateLists(playback_rates, capture_rates, true),
                                      0, 0, below);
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

    /** Start playback + capture connected to the modem's ring buffers (the
     *  radio path: one capture channel mixed down, mono duplicated on
     *  playback). On Windows (WASAPI) both directions are opened by the
     *  modem itself, per cfg.stream_policy: exclusive at the rate asked for in
     *  the driver's native format, or shared at the system mix format with
     *  the conversion stated in streamNotice(). Other platforms and the null
     *  backend use the library: the device is opened at cfg.sample_rate and
     *  the library converts when the hardware runs at another rate.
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

    /** Start a PLAYBACK-ONLY device that plays the sum of `rings` (mono, one
     *  source each) on every channel (ringsReadMixed). The sources are added
     *  up as the device takes them, so one that is late or runs dry is silent
     *  for that time and delays none of the others. Opened with two channels,
     *  or fewer if the system refuses. */
    bool startMixedPlayback(const std::vector<RingBuffer*>& rings,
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
     *  those counts, or when the backend would convert between the counts asked
     *  for and the device's own. There is no fallback to another count. On
     *  Windows both directions are opened by the modem itself per
     *  cfg.stream_policy (see start()); in shared mode the device runs at the
     *  channel count of its system format, so a card shown with 2 channels
     *  there cannot be opened with 8 until its format is changed in the
     *  system's sound settings. */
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
     *  runs at (see HWAudioRates), with the stream mode and sample format of
     *  each direction. Read back from the open device; all zero when no device
     *  is open. A shared-mode direction on Windows reports the device's own
     *  rate even when Windows converts to the requested one, and its
     *  *_announced value is that rate when streamNotice() already said so. */
    HWAudioRates actualRates() const;

    /** Start a CAPTURE-ONLY device that writes mic samples into `capture_ring`.
     *  Used when a stream's audio source is set to Microphone — the mic
     *  callback feeds the per-stream input ring directly. */
    bool startCaptureOnly(RingBuffer& capture_ring,
                          const HWAudioConfig& cfg = HWAudioConfig(),
                          uint32_t channels = 1);

    /** Channels per frame in the ring of a capture-only device: 2 when two
     *  were asked for and the device has them, else 1. */
    uint32_t captureRingChannels() const;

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

    /** The sample rates an explicit rate can open: on Windows the rates both
     *  directions accept in exclusive mode at the selection's channel counts;
     *  on other platforms the rates the devices serve natively. Only rates the
     *  program supports (48000 Hz and up). Empty on error. */
    std::vector<uint32_t> supportedSampleRates(int playback_device,
                                                int capture_device) const;
    /** The same for a selection carrying device identities (see
     *  HWAudioConfig), resolved against a fresh enumeration. */
    std::vector<uint32_t> supportedSampleRates(const HWAudioConfig& sel) const;

    /** The rates each selected device can be opened at: per direction
     *  exclusiveRatesFor() at the selection's channel counts when the platform
     *  has an exclusive mode (WASAPI), else the library's native list, with the
     *  shared-mode (mix) rate added (a shared open runs there). Sorted, no
     *  duplicates; a direction whose device is not found or reports none gets
     *  an empty list. The selection is resolved against a fresh enumeration
     *  like start*(). False when init() has not succeeded or the device list
     *  cannot be read. */
    bool nativeRates(const HWAudioConfig& sel, std::vector<uint32_t>& playback,
                     std::vector<uint32_t>& capture) const;

    /** The automatic device rate for a selection: queryCaps() followed by
     *  resolveAutomaticDeviceRate(caps, sel.playback_channels,
     *  sel.capture_channels, below) (0 = the mono start() path). policy and
     *  shared_notice say how to open. rate 0 and a sentence in message when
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

    /** Ask the selected devices what they take, without opening a stream.
     *  Channel counts probed per direction: 1, 2, the device format's count,
     *  and sel.playback_channels / sel.capture_channels when non-zero. WASAPI:
     *  the driver's exclusive list and the mix format; other backends:
     *  exclusive_capable false and shared_rates = the library's native rates.
     *  False when init() has not succeeded or the device list cannot be read.
     *  `which` limits the question to one direction (a listing that describes
     *  each device once); the other direction is left unqueried. */
    bool queryCaps(const HWAudioConfig& sel, DeviceCaps& out, CapsAsk which = CapsAsk::Both) const;

    /** After a successful radio open: empty when every open direction runs
     *  exclusive (or the platform has no exclusive mode); otherwise the
     *  sentences that say which direction runs shared, why (the exclusive
     *  refusal or the automatic choice), at which device rate, the cost (not
     *  bit for bit, mixed with other programs, the mix-format rate), and any
     *  resampling between which rates; plus a sentence that Windows did not
     *  raise the audio threads' priority when that failed. Cleared by every
     *  start*(). */
    const std::string& streamNotice() const;

    /** Frames handed to the playback device since the last start. */
    uint64_t playbackFramesMoved() const;
    /** Frames taken from the capture device since the last start, gaps
     *  included. */
    uint64_t captureFramesMoved() const;
    /** Samples clamped on float-to-device conversion since the last start. */
    uint64_t playbackClippedSamples() const;

    /** Capture frames dropped because the RX ring was full, since the last
     *  resetIoCounters(). A non-zero value means the engine stalled long
     *  enough to lose samples: the hole shifts OFDM symbol timing, so the
     *  synchronizer should be reset deliberately rather than left to drift. */
    uint64_t captureOverrunFrames() const;

    /** Capture callbacks that lost samples to a full RX ring (each one a
     *  separate hole in the stream), since the last resetIoCounters(). */
    uint64_t captureOverrunEvents() const;

    /** Frames that went into the capture ring after the last event of
     *  captureOverrunEvents(). What the ring holds beyond that number came
     *  before the hole. Read it after the ring's level: a callback at the same
     *  time then puts the hole at most one callback too early, never too late. */
    uint64_t captureFramesSinceOverrun() const;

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
    bool startMixedPlayback(const std::vector<RingBuffer*>& /*rings*/,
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
               const HWAudioConfig& /*cfg*/ = HWAudioConfig(),
               uint32_t /*channels*/ = 1) { return false; }
    uint32_t captureRingChannels() const { return 0; }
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
    bool queryCaps(const HWAudioConfig&, DeviceCaps& out, CapsAsk = CapsAsk::Both) const {
        out = DeviceCaps{};
        return false;
    }
    const std::string& streamNotice() const {
        static const std::string empty;
        return empty;
    }
    uint64_t playbackFramesMoved() const { return 0; }
    uint64_t captureFramesMoved() const { return 0; }
    uint64_t playbackClippedSamples() const { return 0; }
    uint32_t lastRequestedRate() const { return 0; }
    uint32_t rerouteCount() const { return 0; }
    uint64_t captureOverrunFrames() const { return 0; }
    uint64_t captureOverrunEvents() const { return 0; }
    uint64_t captureFramesSinceOverrun() const { return 0; }
    uint64_t playbackUnderrunFrames() const { return 0; }
    void resetIoCounters() {}
private:
    std::string error_;
};

#endif // GW_ENABLE_AUDIO

} // namespace gw
