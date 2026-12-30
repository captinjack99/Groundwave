/**
 * @file wasapi_duplex.hpp
 * @brief The radio path's audio device layer written directly on WASAPI
 *
 * Internal to the library (Windows only, except IoCounters). Asks a driver
 * which sample rates, channel counts, and sample formats it takes in
 * exclusive mode, and runs the playback and capture directions of the radio
 * path on their own event-driven threads, each at its own device's clock,
 * exclusive when the driver allows it and shared otherwise.
 *
 * No Windows type appears here, so including this header pulls in no SDK
 * audio header.
 */
#pragma once

#include "hw_audio.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace gw {
namespace wasapi {

/// Counters shared with HWAudioDevice::Impl (it owns them; the stream threads
/// write them). Same meaning and memory orders as the library path's members.
struct IoCounters {
    std::atomic<uint64_t> capture_overrun_frames{0};
    std::atomic<uint64_t> capture_overrun_events{0};
    /// Frames that went into the capture ring after the last hole. Counted
    /// before they are written, so that a reader of the ring's level never
    /// takes them for older ones; set to 0 before the hole's event is published.
    std::atomic<uint64_t> capture_since_hole{0};
    std::atomic<uint64_t> playback_underrun_frames{0};
    std::atomic<uint64_t> playback_frames{0};     ///< frames handed to the device
    std::atomic<uint64_t> capture_frames{0};      ///< frames taken from the device (gaps included)
    std::atomic<uint64_t> playback_clipped{0};    ///< samples clamped by floatToDevice
    std::atomic<bool>     device_lost{false};
    std::atomic<uint32_t> reroute_count{0};
};

#if defined(GW_ENABLE_AUDIO) && defined(_WIN32)

enum class Direction : uint8_t { Playback, Capture };

enum class RingLayout : uint8_t {
    WholeFrames,    ///< ring frames have the device's channel count
    MonoBroadcast,  ///< playback: one ring sample to every device channel
    MonoAverage,    ///< capture: device channels averaged into one ring sample
};

/// Ask the driver. endpoint_id empty = the system default (eConsole role).
/// channel_counts: the counts to probe (duplicates ignored; the channel count
/// of the device's Windows Sound setting format is always added). Rates
/// probed: 44100, 48000, 88200, 96000, 176400, 192000, 352800, 384000,
/// 705600, 768000. Formats: S16, S24, S24in32, S32, F32. Runs on its own MTA
/// thread, opens no stream. Results are cached per (endpoint id, direction,
/// channel set) for 2 seconds. Fills out.queried, exclusive_capable (true),
/// exclusive (sorted by rate then channels), mix_rate, mix_channels,
/// device_channels, shared_rates = {mix_rate}, and error. False with
/// out.error set when the endpoint cannot be opened or asked.
bool queryDirection(const std::wstring& endpoint_id, Direction dir,
                    const std::vector<uint16_t>& channel_counts,
                    DeviceDirectionCaps& out);

struct OpenRequest {
    std::wstring       endpoint_id;     ///< empty = system default
    uint32_t           rate = 0;
    uint16_t           channels = 0;    ///< device channels; for a mono layout: 0 = pick (1, 2, device format count)
    RingLayout         layout = RingLayout::WholeFrames;
    DeviceStreamPolicy policy = DeviceStreamPolicy::ExclusiveOnly;
    uint32_t           min_period_frames = 0;
};

struct OpenResult {
    DeviceStreamMode   mode = DeviceStreamMode::Shared;
    DeviceSampleFormat format = DeviceSampleFormat::None;
    uint32_t           device_rate = 0;   ///< the rate the device runs at
    uint16_t           channels = 0;      ///< device channels
    uint32_t           period_frames = 0;
    bool               converted = false; ///< shared with AUTOCONVERTPCM
    bool               mmcss = false;     ///< AvSetMmThreadCharacteristics succeeded
    bool               raw_processing = false;  ///< shared: opened with the RAW stream option (no Windows effects)
    bool               ducking_opt_out = false; ///< shared: Windows will not lower this stream for calls (always true for capture, which is not ducked)
    bool               exclusive_refused = false; ///< exclusive control is turned off for the device or refused (shared may still work)
    std::string        exclusive_refusal; ///< non-empty: why exclusive was refused (also set when the open fails)
};

class Duplex {
public:
    /// The counters are held by shared ownership: a stream thread that does
    /// not answer in time is abandoned and may write them after the owner of
    /// the Duplex is gone.
    explicit Duplex(std::shared_ptr<IoCounters> counters);
    ~Duplex();                                  ///< stop()
    Duplex(const Duplex&) = delete;
    Duplex& operator=(const Duplex&) = delete;
    /// Open and start both directions; either pointer may be null for a
    /// direction not used. On failure nothing runs and `error` holds one
    /// sentence naming the direction, the device, the rate, and the reason.
    bool start(const OpenRequest* playback, RingBuffer* tx_ring,
               const OpenRequest* capture,  RingBuffer* rx_ring,
               std::string& error);
    void stop();                                ///< joins both threads; idempotent
    const OpenResult& playback() const;
    const OpenResult& capture() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#endif // GW_ENABLE_AUDIO && _WIN32

} // namespace wasapi
} // namespace gw
