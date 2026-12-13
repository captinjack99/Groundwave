/**
 * @file hw_audio.cpp
 * @brief Hardware audio I/O implementation using miniaudio
 *
 * When GW_ENABLE_AUDIO is defined:
 *   - Includes miniaudio.h with implementation
 *   - Creates duplex device (playback + capture)
 *   - Callbacks read from tx_ring, write to rx_ring
 *
 * When not defined: stub file compiles to nothing.
 */

#ifdef GW_ENABLE_AUDIO

#define MINIAUDIO_IMPLEMENTATION
// Vendored single-header: suppress the int/size_t narrowing warnings it
// trips under /W4 (we removed those from the global suppression set so the
// DSP core gets them — see CMakeLists #25 — but we can't fix third-party
// source). Scoped to just this include via pragma push/pop so our own code
// below is still checked.
#ifdef _MSC_VER
#  pragma warning(push)
#  pragma warning(disable: 4244 4267)
#endif
#include "../external/miniaudio.h"
#ifdef _MSC_VER
#  pragma warning(pop)
#endif
#include "hw_audio.hpp"
#include "wasapi_duplex.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace gw {

// =========================================================================
// Pimpl Implementation (hides miniaudio types from header)
// =========================================================================

struct HWAudioDevice::Impl {
    ::ma_context context;
    ::ma_device  device;
    bool         context_inited = false;
    bool         device_inited  = false;
    uint32_t     requested_rate = 0;   ///< HWAudioConfig::sample_rate of the open device

    // Ring buffer references (set during start())
    RingBuffer* tx_ring = nullptr;
    RingBuffer* rx_ring = nullptr;

    // Per-channel routing for multi-channel playback. When ch_count > 0,
    // the audio callback interleaves these rings into the device output
    // instead of broadcasting tx_ring across all channels. ch_rings[i]
    // feeds output channel i (wrapping with modulo if the device negotiated
    // fewer channels than rings were provided).
    static constexpr size_t MAX_CH_RINGS = 16;
    std::array<RingBuffer*, MAX_CH_RINGS> ch_rings{};
    size_t                                ch_count = 0;

    // Interleave scratch for the multi-channel playback callback. Lives
    // here (not on the realtime callback's stack) — the old code
    // value-initialized a 16×4096×4 B = 256 KB array on EVERY callback,
    // a large frame on the ~1 MB WASAPI audio thread and a pointless
    // per-call zero-init (every element used is written before read).
    // miniaudio invokes the data callback non-reentrantly per device, so
    // a shared member is safe. (#47)
    static constexpr size_t CB_SCRATCH = 4096;
    std::array<std::array<float, CB_SCRATCH>, MAX_CH_RINGS> cb_scratch;

    // I/O counters, device loss, and the reroute count. One set for both
    // paths: the library callbacks below write it, and so do the WASAPI
    // stream threads (wasapi::Duplex), which is why it is a type from
    // wasapi_duplex.hpp (defined on every platform).
    //   capture_overrun_*: RingBuffer::write clamps to the space available
    //     and returns how much it took, so a full RX ring silently discards
    //     the newest samples; without a counter that failure is undiagnosable.
    //   device_lost: set when the device stops unexpectedly (USB unplug,
    //     audio-service restart, format change). isRunning() reports false
    //     once this is set so the engine's recovery path
    //     (recoverAudioDevicesIfNeeded) actually fires.
    //   reroute_count: a direction opened on the System Default was moved to
    //     the new default device (or, on Windows, the default changed while
    //     the stream stays on the old endpoint). Monotonic over the object's
    //     life; the engine compares it with the value it saw.
    // Held by shared ownership: a WASAPI stream thread that the audio layer
    // had to abandon (a driver that never answered) may still write it after
    // this object is gone.
    std::shared_ptr<wasapi::IoCounters> counters_owner = std::make_shared<wasapi::IoCounters>();
    wasapi::IoCounters& counters = *counters_owner;

#if defined(_WIN32)
    // The radio path on Windows (start(), startDuplexChannels() when the
    // library's backend is WASAPI). Declared after `counters`: the stream
    // threads write it, so the Duplex must be destroyed first.
    std::unique_ptr<wasapi::Duplex> duplex;
    bool duplex_open    = false;   ///< the Duplex is running this object's streams
    bool duplex_playback = false;  ///< ... and has a playback direction
    bool duplex_capture  = false;  ///< ... and has a capture direction
#endif
    std::string stream_notice;     ///< HWAudioDevice::streamNotice()

    // startDuplexChannels(): the callback moves whole interleaved frames
    // between the rings and the device, with no averaging or duplication.
    // Written only while no device runs.
    bool        frame_mode = false;
    std::string last_error;
};

// =========================================================================
// Miniaudio Callback
// =========================================================================

// Duplex callback: reads from tx_ring for output, writes to rx_ring from input.
// Must be at file scope (NOT inside namespace gw) so its type matches the
// ma_device_data_proc function-pointer signature exactly.
} // namespace gw

static void audio_callback(::ma_device* pDevice, void* pOutput, const void* pInput,
                           ma_uint32 frameCount) {
    auto* impl = static_cast<gw::HWAudioDevice::Impl*>(pDevice->pUserData);
    if (!impl) return;

    auto* out = static_cast<float*>(pOutput);
    const auto* in = static_cast<const float*>(pInput);
    size_t frames = static_cast<size_t>(frameCount);

    // Frames moved per direction (playbackFramesMoved(), captureFramesMoved()).
    if (out) {
        impl->counters.playback_frames.fetch_add(
            static_cast<uint64_t>(frames), std::memory_order_relaxed);
    }
    if (in) {
        impl->counters.capture_frames.fetch_add(
            static_cast<uint64_t>(frames), std::memory_order_relaxed);
    }

    // Whole-frame mode (startDuplexChannels): the channel counts of the
    // rings are the device's, verified at start. Nothing is mixed.
    if (impl->frame_mode) {
        const ::ma_uint32 fpb = pDevice->playback.channels;
        const ::ma_uint32 fcap = pDevice->capture.channels;
        if (impl->tx_ring && out && fpb > 0) {
            const size_t got = gw::ringReadWholeFrames(*impl->tx_ring, out,
                                                       frames, fpb);
            if (got < frames) {
                impl->counters.playback_underrun_frames.fetch_add(
                    static_cast<uint64_t>(frames - got),
                    std::memory_order_relaxed);
            }
        }
        if (impl->rx_ring && in && fcap > 0) {
            const size_t wrote = gw::ringWriteWholeFrames(*impl->rx_ring, in,
                                                          frames, fcap);
            if (wrote < frames) {
                impl->counters.capture_overrun_frames.fetch_add(
                    static_cast<uint64_t>(frames - wrote),
                    std::memory_order_relaxed);
                impl->counters.capture_overrun_events.fetch_add(
                    1, std::memory_order_release);
            }
        }
        return;
    }

    // The device may have been initialized with 2 channels (some virtual
    // cables refuse mono). Our DSP rings are mono float, so convert here:
    //   - Playback: replicate each ring sample into all output channels.
    //   - Capture:  collapse all input channels to mono via sum/N average.
    ::ma_uint32 pb_ch  = pDevice->playback.channels;
    ::ma_uint32 cap_ch = pDevice->capture.channels;

    // Playback (multi-channel routing): interleave per-stream rings into
    // the device output. Channel i takes its samples from ch_rings[i]; if
    // the device negotiated fewer channels than rings were provided, the
    // surplus stream rings wrap around modulo pb_ch so they still mix into
    // the available channels rather than being silently dropped.
    if (impl->ch_count > 0 && out && pb_ch > 0) {
        constexpr size_t SCRATCH = gw::HWAudioDevice::Impl::CB_SCRATCH;
        // Per-channel temporaries (Impl-resident, not stack — see #47).
        // Pulling N samples per ring per chunk amortizes the atomic load
        // cost in RingBuffer::read.
        auto& ch_scratch = impl->cb_scratch;
        size_t pending = frames;
        size_t out_off = 0;
        while (pending > 0) {
            size_t take = std::min(pending, SCRATCH);
            // Pull `take` samples from each provided ring.
            for (size_t c = 0; c < impl->ch_count; ++c) {
                if (impl->ch_rings[c]) {
                    size_t got = impl->ch_rings[c]->read(ch_scratch[c].data(),
                                                          take);
                    if (got < take) {
                        std::memset(ch_scratch[c].data() + got, 0,
                                    (take - got) * sizeof(float));
                        impl->counters.playback_underrun_frames.fetch_add(
                            static_cast<uint64_t>(take - got),
                            std::memory_order_relaxed);
                    }
                } else {
                    std::memset(ch_scratch[c].data(), 0,
                                take * sizeof(float));
                }
            }
            // Interleave into the device output frames.
            // pb_ch >= 1 is guaranteed by the surrounding `if`.
            for (size_t f = 0; f < take; ++f) {
                // Zero all output channels first, then sum stream rings
                // into their assigned channel (wrapping modulo pb_ch
                // when ch_count > pb_ch so excess streams still mix in).
                for (::ma_uint32 c = 0; c < pb_ch; ++c) {
                    out[(out_off + f) * pb_ch + c] = 0.f;
                }
                for (size_t s = 0; s < impl->ch_count; ++s) {
                    ::ma_uint32 dst = static_cast<::ma_uint32>(s % pb_ch);
                    out[(out_off + f) * pb_ch + dst] += ch_scratch[s][f];
                }
                // Soft clip the sum so multiple streams stacked into the
                // same channel can't drive output past full-scale.
                for (::ma_uint32 c = 0; c < pb_ch; ++c) {
                    float& v = out[(out_off + f) * pb_ch + c];
                    if      (v >  1.f) v =  1.f;
                    else if (v < -1.f) v = -1.f;
                }
            }
            out_off += take;
            pending -= take;
        }
    }
    // Playback (mono broadcast): legacy path. Reads mono samples from
    // tx_ring and broadcasts across all device channels.
    else if (impl->tx_ring && out && pb_ch > 0) {
        if (pb_ch == 1) {
            size_t got = impl->tx_ring->read(out, frames);
            if (got < frames) {
                std::memset(out + got, 0, (frames - got) * sizeof(float));
                impl->counters.playback_underrun_frames.fetch_add(
                    static_cast<uint64_t>(frames - got),
                    std::memory_order_relaxed);
            }
        } else {
            // Read mono into a stack scratch (pull frames worth)
            constexpr size_t SCRATCH = 4096;
            float mono[SCRATCH];
            size_t pending = frames;
            size_t out_off = 0;
            while (pending > 0) {
                size_t want = std::min(pending, SCRATCH);
                size_t got  = impl->tx_ring->read(mono, want);
                if (got == 0) {
                    // Underrun — zero the rest of this output block
                    std::memset(out + out_off * pb_ch, 0,
                                pending * pb_ch * sizeof(float));
                    impl->counters.playback_underrun_frames.fetch_add(
                        static_cast<uint64_t>(pending),
                        std::memory_order_relaxed);
                    break;
                }
                for (size_t f = 0; f < got; ++f) {
                    float v = mono[f];
                    for (::ma_uint32 c = 0; c < pb_ch; ++c) {
                        out[(out_off + f) * pb_ch + c] = v;
                    }
                }
                out_off += got;
                pending -= got;
                if (got < want) {
                    std::memset(out + out_off * pb_ch, 0,
                                pending * pb_ch * sizeof(float));
                    impl->counters.playback_underrun_frames.fetch_add(
                        static_cast<uint64_t>(pending),
                        std::memory_order_relaxed);
                    break;
                }
            }
        }
    }

    // Capture: collapse cap_ch channels into mono, write to RX ring.
    if (impl->rx_ring && in && cap_ch > 0) {
        if (cap_ch == 1) {
            size_t wrote = impl->rx_ring->write(in, frames);
            if (wrote < frames) {
                impl->counters.capture_overrun_frames.fetch_add(
                    static_cast<uint64_t>(frames - wrote),
                    std::memory_order_relaxed);
                impl->counters.capture_overrun_events.fetch_add(
                    1, std::memory_order_release);
            }
        } else {
            // Heap allocation here is rare (only when cap_ch > 1 AND
            // frames > 4096); typical case stays on stack.
            constexpr size_t SCRATCH = 4096;
            float mono[SCRATCH];
            size_t in_off = 0;
            size_t pending = frames;
            float inv_ch = 1.f / static_cast<float>(cap_ch);
            bool lost = false;
            while (pending > 0) {
                size_t take = std::min(pending, SCRATCH);
                for (size_t f = 0; f < take; ++f) {
                    float sum = 0.f;
                    for (::ma_uint32 c = 0; c < cap_ch; ++c) {
                        sum += in[(in_off + f) * cap_ch + c];
                    }
                    mono[f] = sum * inv_ch;
                }
                size_t wrote = impl->rx_ring->write(mono, take);
                if (wrote < take) {
                    impl->counters.capture_overrun_frames.fetch_add(
                        static_cast<uint64_t>(take - wrote),
                        std::memory_order_relaxed);
                    lost = true;
                }
                in_off  += take;
                pending -= take;
            }
            if (lost) {
                impl->counters.capture_overrun_events.fetch_add(
                    1, std::memory_order_release);
            }
        }
    }
}

// Device-state notification (file scope so the type matches
// ma_device_notification_proc). Fires for started / stopped / rerouted /
// interruption. We flag device_lost on an unexpected stop or interruption
// so HWAudioDevice::isRunning() reports false and the engine rebuilds the
// device. (A stop we initiate ourselves also fires this, but stop() has
// already cleared running_, and the next start() resets device_lost, so
// the self-stop case is harmless.)
static void device_notification_callback(
        const ::ma_device_notification* pNotification) {
    if (!pNotification || !pNotification->pDevice) return;
    auto* impl = static_cast<gw::HWAudioDevice::Impl*>(
        pNotification->pDevice->pUserData);
    if (!impl) return;
    if (pNotification->type == ma_device_notification_type_stopped ||
        pNotification->type == ma_device_notification_type_interruption_began) {
        impl->counters.device_lost.store(true, std::memory_order_relaxed);
    }
    if (pNotification->type == ma_device_notification_type_rerouted) {
        impl->counters.reroute_count.fetch_add(1, std::memory_order_relaxed);
    }
}

namespace gw {

// =========================================================================
// Device resolution
// =========================================================================
//
// Enumeration order is not stable: unplugging a device, or the audio
// service reordering endpoints, shifts every index after it, and every
// HWAudioDevice enumerates afresh in init(). A selection therefore has to
// be resolved against the enumeration the device is opened from, by
// something that does identify the device — the backend's own device id,
// then the name. Indexing a list with an ordinal taken from another list
// opens whichever soundcard holds that slot now, with ma_device_init
// reporting success.

namespace {

enum class DevLookup { UseDefault, Found, Missing };

/** One direction of a selection: the index and the identity the caller
 *  chose it by (see HWAudioConfig). */
struct DevSelection {
    int                         index;
    const std::vector<uint8_t>* raw_id;
    const std::string*          name;
};

DevSelection playbackSelection(const HWAudioConfig& c) {
    return {c.playback_device, &c.playback_raw_id, &c.playback_name};
}
DevSelection captureSelection(const HWAudioConfig& c) {
    return {c.capture_device, &c.capture_raw_id, &c.capture_name};
}

DevLookup resolveDevice(const std::vector<AudioDeviceInfo>& cached,
                        const DevSelection& sel,
                        ::ma_device_info* infos, ::ma_uint32 count,
                        const char* kind, ::ma_device_id** out_id) {
    *out_id = nullptr;
    const std::vector<uint8_t>* want_id   = sel.raw_id;
    const std::string*          want_name = sel.name;
    if (want_id->empty() && want_name->empty()) {
        // No identity given: the index, in this object's own enumeration.
        if (sel.index < 0) return DevLookup::UseDefault;
        if (static_cast<size_t>(sel.index) >= cached.size()) {
            std::fprintf(stderr,
                "[audio] %s device index %d is outside the %zu device(s) "
                "enumerated at init()\n",
                kind, sel.index, cached.size());
            return DevLookup::Missing;
        }
        const AudioDeviceInfo& at = cached[static_cast<size_t>(sel.index)];
        want_id   = &at.raw_id;
        want_name = &at.name;
    }

    if (want_id->size() == sizeof(::ma_device_id)) {
        for (::ma_uint32 i = 0; i < count; ++i) {
            if (std::memcmp(&infos[i].id, want_id->data(),
                            sizeof(::ma_device_id)) == 0) {
                *out_id = &infos[i].id;
                return DevLookup::Found;
            }
        }
    }
    if (!want_name->empty()) {
        ::ma_uint32 matches = 0, first = 0;
        for (::ma_uint32 i = 0; i < count; ++i) {
            if (*want_name == infos[i].name) {
                if (matches++ == 0) first = i;
            }
        }
        if (matches == 1) {
            *out_id = &infos[first].id;
            return DevLookup::Found;
        }
        if (matches > 1) {
            // Several devices share the name (two identical USB interfaces):
            // the one at the chosen position if it is one of them, and
            // otherwise none — a transmit path must not guess.
            if (sel.index >= 0 && static_cast<::ma_uint32>(sel.index) < count &&
                *want_name == infos[sel.index].name) {
                *out_id = &infos[sel.index].id;
                return DevLookup::Found;
            }
            std::fprintf(stderr,
                "[audio] %s device '%s' is ambiguous: %u devices have that "
                "name\n", kind, want_name->c_str(),
                static_cast<unsigned>(matches));
            return DevLookup::Missing;
        }
    }
    std::fprintf(stderr,
        "[audio] %s device '%s' is not present\n",
        kind, want_name->c_str());
    return DevLookup::Missing;
}

/** Re-enumerate and resolve one selection to a live device id. Returns
 *  false only when the selection names a device that is not there (or
 *  cannot be told apart from another); the system default yields a null
 *  id. */
bool resolveIdFromContext(::ma_context& ctx,
                          const std::vector<AudioDeviceInfo>& cached,
                          bool capture, const DevSelection& sel,
                          ::ma_device_id** out_id) {
    *out_id = nullptr;
    if (sel.index < 0 && sel.raw_id->empty() && sel.name->empty()) return true;
    ::ma_device_info* pb_infos = nullptr;  ::ma_uint32 pb_count = 0;
    ::ma_device_info* cap_infos = nullptr; ::ma_uint32 cap_count = 0;
    if (::ma_context_get_devices(&ctx, &pb_infos, &pb_count,
                                  &cap_infos, &cap_count) != MA_SUCCESS) {
        return false;
    }
    return resolveDevice(cached, sel,
                         capture ? cap_infos : pb_infos,
                         capture ? cap_count : pb_count,
                         capture ? "capture" : "playback",
                         out_id) != DevLookup::Missing;
}

} // anonymous

// =========================================================================
// The radio path on Windows (WASAPI, driven by wasapi::Duplex)
// =========================================================================

namespace {

#if defined(_WIN32)

// The endpoint id is read from a resolved library id as the `wasapi` member of
// the library's id union: a NUL-terminated wide string of at most 64 units.
static_assert(sizeof(::ma_device_id::wasapi) == 64 * sizeof(wchar_t),
              "the WASAPI endpoint id layout of the audio library changed");

/// The endpoint id string of a resolved device; empty for the system default
/// (a null id), which the WASAPI layer opens as the console default endpoint.
std::wstring endpointIdOf(const ::ma_device_id* id) {
    if (!id) return std::wstring();
    const wchar_t* w = reinterpret_cast<const wchar_t*>(id->wasapi);
    size_t n = 0;
    while (n < 64 && w[n] != 0) ++n;
    return std::wstring(w, n);
}

bool isWasapiBackend(const HWAudioDevice::Impl& impl) {
    return impl.context.backend == ::ma_backend_wasapi;
}

/// The sentences of HWAudioDevice::streamNotice() for the two open results.
/// Empty when every open direction is exclusive and the priority was raised.
std::string buildStreamNotice(const wasapi::OpenResult& pb, bool has_pb,
                              const wasapi::OpenResult& cap, bool has_cap,
                              uint32_t requested_rate) {
    std::string out;
    auto add = [&out](const std::string& sentence) {
        if (sentence.empty()) return;
        if (!out.empty()) out += ' ';
        out += sentence;
    };
    auto shared = [&](const wasapi::OpenResult& r, const char* dir) {
        if (r.mode != DeviceStreamMode::Shared) return;
        add(r.exclusive_refusal);
        char buf[512];
        std::snprintf(buf, sizeof(buf),
            "The %s device runs in shared mode at %u Hz, the rate of the "
            "Windows audio engine. The engine mixes the signal with other "
            "programs' sounds and converts it, so it is not passed bit for bit.",
            dir, static_cast<unsigned>(r.device_rate));
        add(buf);
        if (!r.raw_processing) {
            std::snprintf(buf, sizeof(buf),
                "Windows' sound effects for the %s device stay on (the device "
                "did not accept raw mode), so noise suppression, gain control, "
                "or an equalizer may alter the signal.", dir);
            add(buf);
        }
        if (!r.ducking_opt_out) {
            std::snprintf(buf, sizeof(buf),
                "Windows can lower the %s volume while another program holds a "
                "call.", dir);
            add(buf);
        }
        if (r.converted) {
            std::snprintf(buf, sizeof(buf),
                "Windows converts the %s audio between %u Hz and %u Hz.",
                dir, static_cast<unsigned>(requested_rate),
                static_cast<unsigned>(r.device_rate));
            add(buf);
        }
    };
    if (has_pb)  shared(pb, "playback");
    if (has_cap) shared(cap, "capture");
    if ((has_pb && !pb.mmcss) || (has_cap && !cap.mmcss)) {
        add("Windows did not raise the audio threads' priority; glitches are "
            "more likely under load.");
    }
    return out;
}

/// Open and start both directions of the radio path through the WASAPI layer.
/// `whole_frames`: startDuplexChannels() (exact channel counts, whole frames)
/// as against start() (mono rings, channels picked by the device). Returns
/// false with a sentence in `error`; on success the Impl records the open
/// directions and the stream notice. The caller has zeroed the counters.
bool openWasapiRadio(HWAudioDevice::Impl& impl, RingBuffer& tx_ring,
                     RingBuffer& rx_ring, const HWAudioConfig& cfg,
                     const ::ma_device_id* pb_id, const ::ma_device_id* cap_id,
                     bool whole_frames, std::string& error) {
    wasapi::OpenRequest pb;
    pb.endpoint_id       = endpointIdOf(pb_id);
    pb.rate              = cfg.sample_rate;
    pb.channels          = whole_frames ? cfg.playback_channels : uint16_t(0);
    pb.layout            = whole_frames ? wasapi::RingLayout::WholeFrames
                                        : wasapi::RingLayout::MonoBroadcast;
    pb.policy            = cfg.stream_policy;
    pb.min_period_frames = cfg.buffer_frames;
    wasapi::OpenRequest cap = pb;
    cap.endpoint_id      = endpointIdOf(cap_id);
    cap.channels         = whole_frames ? cfg.capture_channels : uint16_t(0);
    cap.layout           = whole_frames ? wasapi::RingLayout::WholeFrames
                                        : wasapi::RingLayout::MonoAverage;

    if (!impl.duplex) impl.duplex = std::make_unique<wasapi::Duplex>(impl.counters_owner);
    impl.counters.device_lost.store(false, std::memory_order_relaxed);
    if (!impl.duplex->start(&pb, &tx_ring, &cap, &rx_ring, error)) {
        if (error.empty()) error = "The audio device could not be opened.";
        return false;
    }
    impl.duplex_open     = true;
    impl.duplex_playback = true;
    impl.duplex_capture  = true;
    impl.stream_notice   = buildStreamNotice(impl.duplex->playback(), true,
                                             impl.duplex->capture(), true,
                                             cfg.sample_rate);
    return true;
}

#else

bool isWasapiBackend(const HWAudioDevice::Impl&) { return false; }

#endif // _WIN32

/// Library-backend native rates of one resolved device (the shared-mode
/// list). A device the library cannot describe gives an empty list.
bool nativeRatesOf(::ma_context& ctx, ::ma_device_type kind,
                   const ::ma_device_id* id, std::vector<uint32_t>& sink) {
    // Copy the id (only the id field is reliably stable across the returned
    // pointer's lifetime), then query into a LOCAL info struct. The system
    // default is asked for with a null id: the header of the audio library
    // says a null id in a device-info query describes the default device, the
    // same device a start opens with a null id.
    ::ma_device_info detailed{};
    const ::ma_device_id* query_id = nullptr;
    if (id) {
        detailed.id = *id;
        query_id = &detailed.id;
    }
    if (::ma_context_get_device_info(&ctx, kind, query_id, &detailed) != MA_SUCCESS)
        return false;
    for (::ma_uint32 i = 0; i < detailed.nativeDataFormatCount; ++i) {
        const ::ma_uint32 sr = detailed.nativeDataFormats[i].sampleRate;
        if (sr > 0) sink.push_back(sr);
    }
    return true;
}

} // anonymous

// =========================================================================
// HWAudioDevice Implementation
// =========================================================================

HWAudioDevice::HWAudioDevice() {
    impl_ = new Impl();
}

HWAudioDevice::~HWAudioDevice() {
    stop();
    if (impl_) {
        if (impl_->context_inited) {
            ::ma_context_uninit(&impl_->context);
        }
        delete impl_;
    }
}

namespace {

/// Snapshot the context's device lists (names, positions, backend ids).
void enumerateInto(::ma_context& ctx, std::vector<AudioDeviceInfo>& playback,
                   std::vector<AudioDeviceInfo>& capture) {
    ::ma_device_info* pb_infos = nullptr;
    ::ma_uint32 pb_count = 0;
    ::ma_device_info* cap_infos = nullptr;
    ::ma_uint32 cap_count = 0;
    if (::ma_context_get_devices(&ctx, &pb_infos, &pb_count,
                                 &cap_infos, &cap_count) != MA_SUCCESS) return;
    auto snapshot = [](::ma_device_info* infos, ::ma_uint32 count,
                       std::vector<AudioDeviceInfo>& sink) {
        sink.clear();
        for (::ma_uint32 i = 0; i < count; ++i) {
            AudioDeviceInfo info;
            info.name = infos[i].name;
            info.id = i;
            info.is_default = infos[i].isDefault != 0;
            info.raw_id.resize(sizeof(::ma_device_id));
            std::memcpy(info.raw_id.data(), &infos[i].id,
                        sizeof(::ma_device_id));
            sink.push_back(std::move(info));
        }
    };
    snapshot(pb_infos,  pb_count,  playback);
    snapshot(cap_infos, cap_count, capture);
}

} // anonymous

bool HWAudioDevice::init() {
    if (impl_->context_inited) return true;

    ::ma_result result = ::ma_context_init(nullptr, 0, nullptr, &impl_->context);
    if (result != MA_SUCCESS) return false;
    impl_->context_inited = true;
    enumerateInto(impl_->context, pb_devices_, cap_devices_);
    return true;
}

bool HWAudioDevice::initNullBackend() {
    if (impl_->context_inited) return true;
    const ::ma_backend backends[] = { ::ma_backend_null };
    ::ma_result result = ::ma_context_init(backends, 1, nullptr, &impl_->context);
    if (result != MA_SUCCESS) return false;
    impl_->context_inited = true;
    enumerateInto(impl_->context, pb_devices_, cap_devices_);
    return true;
}

bool HWAudioDevice::start(RingBuffer& tx_ring, RingBuffer& rx_ring,
                           const HWAudioConfig& cfg) {
    if (running_) stop();
    // Set before anything can fail: lastRequestedRate() is what a failed
    // automatic open steps down from.
    impl_->requested_rate = cfg.sample_rate;
    impl_->stream_notice.clear();
    if (!impl_->context_inited && !init()) return false;
    // Zero the I/O counters while no callback can run: done after the
    // device starts, the two stores could straddle a callback and break the
    // events-after-frames ordering captureOverrunEvents() relies on.
    resetIoCounters();
    impl_->last_error.clear();
    impl_->frame_mode = false;

    impl_->tx_ring = &tx_ring;
    impl_->rx_ring = &rx_ring;

    // Resolve device IDs
    ::ma_device_info* pb_infos = nullptr;
    ::ma_uint32 pb_count = 0;
    ::ma_device_info* cap_infos = nullptr;
    ::ma_uint32 cap_count = 0;
    if (::ma_context_get_devices(&impl_->context,
                                  &pb_infos, &pb_count,
                                  &cap_infos, &cap_count) != MA_SUCCESS) {
        return false;
    }

    ::ma_device_id* pb_id = nullptr;
    ::ma_device_id* cap_id = nullptr;
    if (resolveDevice(pb_devices_, playbackSelection(cfg), pb_infos, pb_count,
                      "playback", &pb_id) == DevLookup::Missing) {
        return false;
    }
    if (resolveDevice(cap_devices_, captureSelection(cfg), cap_infos, cap_count,
                      "capture", &cap_id) == DevLookup::Missing) {
        return false;
    }

#if defined(_WIN32)
    if (isWasapiBackend(*impl_)) {
        std::string error;
        if (openWasapiRadio(*impl_, tx_ring, rx_ring, cfg, pb_id, cap_id,
                            false, error)) {
            running_ = true;
            return true;
        }
        impl_->last_error = error;
        impl_->tx_ring = nullptr;
        impl_->rx_ring = nullptr;
        return false;
    }
#endif

    // Try a sequence of channel-count combinations. Some virtual-cable
    // drivers (e.g. VB-CABLE 16ch) refuse mono and require ≥ 2 channels.
    // miniaudio will down-mix to mono inside the callback so our DSP
    // still sees 1-channel data — but the OS device must accept the
    // negotiated channel count first. (Channel counts are explicitly
    // requested in the config; miniaudio's auto-conversion handles the
    // rest in user-space when device formats differ.)
    struct ChannelTry { ::ma_uint32 pb_ch, cap_ch; };
    const ChannelTry attempts[] = {
        {1, 1},   // ideal: mono in/out
        {2, 1},   // VAC 16ch playback often refuses mono
        {1, 2},   // some interfaces capture-only-stereo
        {2, 2},
        {0, 0},   // 0 = "use device's native channel count"
    };

    ::ma_result last_err = MA_ERROR;
    for (const auto& a : attempts) {
        ::ma_device_config config =
            ::ma_device_config_init(::ma_device_type_duplex);
        config.sampleRate         = cfg.sample_rate;
        config.playback.format    = ::ma_format_f32;
        config.playback.channels  = a.pb_ch;
        config.capture.format     = ::ma_format_f32;
        config.capture.channels   = a.cap_ch;
        config.periodSizeInFrames = cfg.buffer_frames;
        // Shared-mode WASAPI otherwise converts to the requested rate inside
        // the OS (AUTOCONVERTPCM) and reports that rate as the device's own,
        // which hides a device that does not run at it. With this set the
        // device is opened at its native rate and miniaudio converts, so
        // internalSampleRate is the truth (see actualRates()).
        config.wasapi.noAutoConvertSRC = MA_TRUE;
        // Core Audio: run the device at the rate asked for instead of keeping
        // the system rate and resampling (the member exists on every
        // platform and is read by the Core Audio backend only). It changes
        // the device's nominal rate in Audio MIDI Setup while the modem runs.
        config.coreaudio.allowNominalSampleRateChange = MA_TRUE;
        // (Only this duplex path carries the modem signal. The playback-only,
        // multichannel-playback and capture-only paths are the decoded-audio
        // monitor and microphone inputs, which keep the OS conversion.)
        // Whatever resampling that leaves to miniaudio gets its steepest
        // anti-alias filter (the default order is lower).
        config.resampling.linear.lpfOrder = MA_MAX_FILTER_ORDER;
        config.dataCallback         = audio_callback;
        config.notificationCallback = device_notification_callback;
        config.pUserData          = impl_;
        if (pb_id)  config.playback.pDeviceID = pb_id;
        if (cap_id) config.capture.pDeviceID  = cap_id;

        last_err = ::ma_device_init(&impl_->context, &config, &impl_->device);
        if (last_err == MA_SUCCESS) {
            impl_->device_inited = true;
            last_err = ::ma_device_start(&impl_->device);
            if (last_err == MA_SUCCESS) {
                running_ = true;
                impl_->counters.device_lost.store(false, std::memory_order_relaxed);
                return true;
            }
            ::ma_device_uninit(&impl_->device);
            impl_->device_inited = false;
        }
    }
    {
        char m[320];
        std::snprintf(m, sizeof(m),
            "The device could not be opened at %u Hz (%s).",
            static_cast<unsigned>(cfg.sample_rate),
            ::ma_result_description(last_err));
        impl_->last_error = m;
    }
    return false;
}

bool HWAudioDevice::startDuplexChannels(RingBuffer& playback_ring,
                                         RingBuffer& capture_ring,
                                         const HWAudioConfig& cfg) {
    if (running_) stop();
    impl_->requested_rate = cfg.sample_rate;   // also when this open fails
    impl_->stream_notice.clear();
    impl_->last_error.clear();
    impl_->frame_mode = false;

    const uint32_t want_pb  = cfg.playback_channels;
    const uint32_t want_cap = cfg.capture_channels;
    char msg[640];
    if (want_pb < 1 || want_pb > kMaxDeviceChannels ||
        want_cap < 1 || want_cap > kMaxDeviceChannels) {
        std::snprintf(msg, sizeof(msg),
            "The device must have between 1 and %u capture channels and "
            "between 1 and %u playback channels (asked for %u and %u).",
            static_cast<unsigned>(kMaxDeviceChannels),
            static_cast<unsigned>(kMaxDeviceChannels),
            static_cast<unsigned>(want_cap), static_cast<unsigned>(want_pb));
        impl_->last_error = msg;
        return false;
    }
    if (!impl_->context_inited && !init()) {
        impl_->last_error = "The audio system could not be initialized.";
        return false;
    }
    resetIoCounters();

    ::ma_device_info* pb_infos = nullptr;
    ::ma_uint32 pb_count = 0;
    ::ma_device_info* cap_infos = nullptr;
    ::ma_uint32 cap_count = 0;
    if (::ma_context_get_devices(&impl_->context, &pb_infos, &pb_count,
                                 &cap_infos, &cap_count) != MA_SUCCESS) {
        impl_->last_error = "The audio devices could not be listed.";
        return false;
    }
    ::ma_device_id* pb_id = nullptr;
    ::ma_device_id* cap_id = nullptr;
    if (resolveDevice(pb_devices_, playbackSelection(cfg), pb_infos, pb_count,
                      "playback", &pb_id) == DevLookup::Missing) {
        impl_->last_error = "The chosen playback device was not found, or "
                            "its name is ambiguous.";
        return false;
    }
    if (resolveDevice(cap_devices_, captureSelection(cfg), cap_infos, cap_count,
                      "capture", &cap_id) == DevLookup::Missing) {
        impl_->last_error = "The chosen capture device was not found, or "
                            "its name is ambiguous.";
        return false;
    }

    impl_->tx_ring = &playback_ring;
    impl_->rx_ring = &capture_ring;

#if defined(_WIN32)
    if (isWasapiBackend(*impl_)) {
        std::string error;
        if (openWasapiRadio(*impl_, playback_ring, capture_ring, cfg, pb_id,
                            cap_id, true, error)) {
            running_ = true;
            return true;
        }
        impl_->last_error = error;
        impl_->tx_ring = nullptr;
        impl_->rx_ring = nullptr;
        return false;
    }
#endif

    // At most two tries with the same counts. The second hands the device its
    // own channel maps: with equal counts but different maps miniaudio routes
    // channels between its default map and the device's.
    ::ma_channel pb_map[MA_MAX_CHANNELS] = {};
    ::ma_channel cap_map[MA_MAX_CHANNELS] = {};
    bool use_maps = false;
    std::string failure;
    for (int attempt = 0; attempt < 2; ++attempt) {
        ::ma_device_config config =
            ::ma_device_config_init(::ma_device_type_duplex);
        config.sampleRate         = cfg.sample_rate;
        config.playback.format    = ::ma_format_f32;
        config.playback.channels  = want_pb;
        config.capture.format     = ::ma_format_f32;
        config.capture.channels   = want_cap;
        config.periodSizeInFrames = cfg.buffer_frames;
        config.wasapi.noAutoConvertSRC = MA_TRUE;   // as in start()
        config.coreaudio.allowNominalSampleRateChange = MA_TRUE;   // as in start()
        config.resampling.linear.lpfOrder = MA_MAX_FILTER_ORDER;
        config.dataCallback         = audio_callback;
        config.notificationCallback = device_notification_callback;
        config.pUserData          = impl_;
        if (pb_id)  config.playback.pDeviceID = pb_id;
        if (cap_id) config.capture.pDeviceID  = cap_id;
        if (use_maps) {
            config.playback.pChannelMap = pb_map;
            config.capture.pChannelMap  = cap_map;
        }

        const ::ma_result r =
            ::ma_device_init(&impl_->context, &config, &impl_->device);
        if (r != MA_SUCCESS) {
            std::snprintf(msg, sizeof(msg),
                "The device could not be opened at %u Hz with %u capture and %u "
                "playback channels (%s). Choose a device that has these "
                "channels, or lower the channel counts.",
                static_cast<unsigned>(cfg.sample_rate),
                static_cast<unsigned>(want_cap), static_cast<unsigned>(want_pb),
                ::ma_result_description(r));
            failure = msg;
            break;
        }

        ::ma_device& d = impl_->device;
        const bool counts_ok =
            d.playback.internalChannels == want_pb &&
            d.capture.internalChannels  == want_cap &&
            d.playback.channels == want_pb && d.capture.channels == want_cap;
        const bool conv = d.playback.converter.hasChannelConverter ||
                          d.capture.converter.hasChannelConverter;
        if (counts_ok && !conv) {
            impl_->device_inited = true;
            impl_->frame_mode = true;
            const ::ma_result sr = ::ma_device_start(&d);
            if (sr == MA_SUCCESS) {
                running_ = true;
                impl_->counters.device_lost.store(false, std::memory_order_relaxed);
                return true;
            }
            impl_->frame_mode = false;
            ::ma_device_uninit(&d);
            impl_->device_inited = false;
            std::snprintf(msg, sizeof(msg),
                "The device opened with %u capture and %u playback channels "
                "but would not start (%s).", static_cast<unsigned>(want_cap),
                static_cast<unsigned>(want_pb), ::ma_result_description(sr));
            failure = msg;
            break;
        }
        if (counts_ok && conv && !use_maps) {
            // Same counts, different channel order: retry with the device's map.
            std::memcpy(pb_map, d.playback.internalChannelMap, sizeof(pb_map));
            std::memcpy(cap_map, d.capture.internalChannelMap, sizeof(cap_map));
            ::ma_device_uninit(&d);
            use_maps = true;
            continue;
        }
        std::snprintf(msg, sizeof(msg),
            "The device cannot be opened with %u capture and %u playback "
            "channels as they are: it runs with %u capture and %u playback "
            "channels, and the audio system would convert between them. Set the "
            "device's format to %u capture and %u playback channels in the "
            "system's sound settings, or choose another device.",
            static_cast<unsigned>(want_cap), static_cast<unsigned>(want_pb),
            static_cast<unsigned>(d.capture.internalChannels),
            static_cast<unsigned>(d.playback.internalChannels),
            static_cast<unsigned>(want_cap), static_cast<unsigned>(want_pb));
        failure = msg;
        ::ma_device_uninit(&d);
        break;
    }
    impl_->last_error = failure.empty()
        ? std::string("The device could not be opened.") : failure;
    impl_->tx_ring = nullptr;
    impl_->rx_ring = nullptr;
    return false;
}

uint32_t HWAudioDevice::actualCaptureChannels() const {
#if defined(_WIN32)
    if (impl_ && impl_->duplex_open) {
        return impl_->duplex_capture ? impl_->duplex->capture().channels : 0u;
    }
#endif
    if (!impl_ || !impl_->device_inited) return 0;
    const ::ma_device_type t = impl_->device.type;
    if (t == ::ma_device_type_playback) return 0;
    return static_cast<uint32_t>(impl_->device.capture.channels);
}

const std::string& HWAudioDevice::lastError() const {
    static const std::string none;
    return impl_ ? impl_->last_error : none;
}

void HWAudioDevice::stop() {
#if defined(_WIN32)
    if (impl_->duplex) impl_->duplex->stop();   // joins the stream threads
    impl_->duplex_open     = false;
    impl_->duplex_playback = false;
    impl_->duplex_capture  = false;
#endif
    if (impl_->device_inited) {
        ::ma_device_stop(&impl_->device);
        ::ma_device_uninit(&impl_->device);
        impl_->device_inited = false;
    }
    impl_->tx_ring = nullptr;
    impl_->rx_ring = nullptr;
    impl_->ch_rings.fill(nullptr);
    impl_->ch_count = 0;
    impl_->frame_mode = false;
    running_ = false;
}

bool HWAudioDevice::startPlaybackOnly(RingBuffer& playback_ring,
                                       const HWAudioConfig& cfg) {
    if (running_) stop();
    impl_->stream_notice.clear();
    if (!impl_->context_inited && !init()) return false;
    // Zero the I/O counters while no callback can run: done after the
    // device starts, the two stores could straddle a callback and break the
    // events-after-frames ordering captureOverrunEvents() relies on.
    resetIoCounters();

    // tx_ring drives the audio_callback's playback path; we leave rx_ring
    // null so the capture branch is skipped naturally.
    impl_->last_error.clear();
    impl_->frame_mode = false;
    impl_->tx_ring = &playback_ring;
    impl_->rx_ring = nullptr;
    impl_->requested_rate = cfg.sample_rate;

    ::ma_device_id* pb_id = nullptr;
    if (!resolveIdFromContext(impl_->context, pb_devices_, false,
                              playbackSelection(cfg), &pb_id)) return false;

    // Negotiate channels: try mono, fall back to stereo (mono → stereo
    // dup happens in audio_callback).
    ::ma_uint32 ch_attempts[] = {1, 2, 0};
    for (::ma_uint32 ch : ch_attempts) {
        ::ma_device_config config =
            ::ma_device_config_init(::ma_device_type_playback);
        config.sampleRate         = cfg.sample_rate;
        config.playback.format    = ::ma_format_f32;
        config.playback.channels  = ch;
        config.periodSizeInFrames = cfg.buffer_frames;
        config.dataCallback         = audio_callback;
        config.notificationCallback = device_notification_callback;
        config.pUserData          = impl_;
        if (pb_id) config.playback.pDeviceID = pb_id;

        if (::ma_device_init(&impl_->context, &config, &impl_->device) == MA_SUCCESS) {
            impl_->device_inited = true;
            if (::ma_device_start(&impl_->device) == MA_SUCCESS) {
                running_ = true;
                impl_->counters.device_lost.store(false, std::memory_order_relaxed);
                return true;
            }
            ::ma_device_uninit(&impl_->device);
            impl_->device_inited = false;
        }
    }
    return false;
}

bool HWAudioDevice::startMultiChannelPlayback(
        const std::vector<RingBuffer*>& channel_rings,
        const HWAudioConfig& cfg)
{
    if (running_) stop();
    impl_->stream_notice.clear();
    if (!impl_->context_inited && !init()) return false;
    if (channel_rings.empty()) return false;

    // Stash the rings into the Impl so audio_callback can find them.
    size_t n = std::min<size_t>(channel_rings.size(),
                                 gw::HWAudioDevice::Impl::MAX_CH_RINGS);
    impl_->ch_rings.fill(nullptr);
    for (size_t i = 0; i < n; ++i) impl_->ch_rings[i] = channel_rings[i];
    impl_->ch_count = n;
    impl_->requested_rate = cfg.sample_rate;
    impl_->last_error.clear();
    impl_->frame_mode = false;
    impl_->tx_ring = nullptr;
    impl_->rx_ring = nullptr;

    ::ma_device_id* pb_id = nullptr;
    if (!resolveIdFromContext(impl_->context, pb_devices_, false,
                              playbackSelection(cfg), &pb_id)) {
        impl_->ch_rings.fill(nullptr);
        impl_->ch_count = 0;
        return false;
    }

    // Channel-count negotiation: try the full set first, then progressively
    // smaller standard layouts. The callback handles wrap-around when the
    // device gives us fewer channels than rings were provided.
    ::ma_uint32 desired = static_cast<::ma_uint32>(n);
    ::ma_uint32 attempts[5];
    int a = 0;
    attempts[a++] = desired;
    if (desired > 2) attempts[a++] = 2;
    if (desired != 1) attempts[a++] = 1;
    attempts[a++] = 0;  // native
    int attempt_count = a;

    for (int i = 0; i < attempt_count; ++i) {
        ::ma_uint32 ch = attempts[i];
        // Skip duplicates introduced by clamping (e.g., desired == 2).
        bool dup = false;
        for (int j = 0; j < i; ++j) {
            if (attempts[j] == ch) { dup = true; break; }
        }
        if (dup) continue;

        ::ma_device_config config =
            ::ma_device_config_init(::ma_device_type_playback);
        config.sampleRate         = cfg.sample_rate;
        config.playback.format    = ::ma_format_f32;
        config.playback.channels  = ch;
        config.periodSizeInFrames = cfg.buffer_frames;
        config.dataCallback         = audio_callback;
        config.notificationCallback = device_notification_callback;
        config.pUserData          = impl_;
        if (pb_id) config.playback.pDeviceID = pb_id;

        if (::ma_device_init(&impl_->context, &config, &impl_->device) == MA_SUCCESS) {
            impl_->device_inited = true;
            if (::ma_device_start(&impl_->device) == MA_SUCCESS) {
                running_ = true;
                impl_->counters.device_lost.store(false, std::memory_order_relaxed);
                return true;
            }
            ::ma_device_uninit(&impl_->device);
            impl_->device_inited = false;
        }
    }

    // Failed — clear the routing so a later call to start() works cleanly.
    impl_->ch_rings.fill(nullptr);
    impl_->ch_count = 0;
    return false;
}

uint64_t HWAudioDevice::captureOverrunFrames() const {
    if (!impl_) return 0;
    return impl_->counters.capture_overrun_frames.load(std::memory_order_relaxed);
}

uint64_t HWAudioDevice::captureOverrunEvents() const {
    if (!impl_) return 0;
    // Acquire pairs with the release increment in the capture callback:
    // an event observed here has its lost samples already visible in
    // captureOverrunFrames(), which is added (relaxed) before the event.
    return impl_->counters.capture_overrun_events.load(std::memory_order_acquire);
}

uint64_t HWAudioDevice::playbackUnderrunFrames() const {
    if (!impl_) return 0;
    return impl_->counters.playback_underrun_frames.load(std::memory_order_relaxed);
}

uint64_t HWAudioDevice::playbackFramesMoved() const {
    if (!impl_) return 0;
    return impl_->counters.playback_frames.load(std::memory_order_relaxed);
}

uint64_t HWAudioDevice::captureFramesMoved() const {
    if (!impl_) return 0;
    return impl_->counters.capture_frames.load(std::memory_order_relaxed);
}

uint64_t HWAudioDevice::playbackClippedSamples() const {
    if (!impl_) return 0;
    return impl_->counters.playback_clipped.load(std::memory_order_relaxed);
}

const std::string& HWAudioDevice::streamNotice() const {
    static const std::string none;
    return impl_ ? impl_->stream_notice : none;
}

void HWAudioDevice::resetIoCounters() {
    if (!impl_) return;
    // device_lost and reroute_count are not I/O counters: the first is set
    // false by the open itself, the second is monotonic over the object.
    impl_->counters.capture_overrun_frames.store(0, std::memory_order_relaxed);
    impl_->counters.capture_overrun_events.store(0, std::memory_order_relaxed);
    impl_->counters.playback_underrun_frames.store(0, std::memory_order_relaxed);
    impl_->counters.playback_frames.store(0, std::memory_order_relaxed);
    impl_->counters.capture_frames.store(0, std::memory_order_relaxed);
    impl_->counters.playback_clipped.store(0, std::memory_order_relaxed);
}

uint32_t HWAudioDevice::actualPlaybackChannels() const {
#if defined(_WIN32)
    if (impl_ && impl_->duplex_open) {
        return impl_->duplex_playback ? impl_->duplex->playback().channels : 0u;
    }
#endif
    if (!impl_ || !impl_->device_inited) return 0;
    return static_cast<uint32_t>(impl_->device.playback.channels);
}

HWAudioRates HWAudioDevice::actualRates() const {
    HWAudioRates r;
#if defined(_WIN32)
    if (impl_ && impl_->duplex_open) {
        r.requested = impl_->requested_rate;
        // A shared direction runs at the Windows engine's rate; when that is
        // not the requested one, the stream notice has said so.
        auto fill = [&](const wasapi::OpenResult& o, uint32_t& rate,
                        DeviceStreamMode& mode, DeviceSampleFormat& format,
                        uint32_t& announced) {
            rate = o.device_rate;
            mode = o.mode;
            format = o.format;
            announced = (o.mode == DeviceStreamMode::Shared &&
                         o.device_rate != r.requested) ? o.device_rate : 0u;
        };
        if (impl_->duplex_playback)
            fill(impl_->duplex->playback(), r.playback, r.playback_mode,
                 r.playback_format, r.playback_announced);
        if (impl_->duplex_capture)
            fill(impl_->duplex->capture(), r.capture, r.capture_mode,
                 r.capture_format, r.capture_announced);
        return r;
    }
#endif
    if (!impl_ || !impl_->device_inited) return r;
    r.requested = impl_->requested_rate;
    const ::ma_device_type t = impl_->device.type;
    if (t == ::ma_device_type_playback || t == ::ma_device_type_duplex)
        r.playback = static_cast<uint32_t>(impl_->device.playback.internalSampleRate);
    if (t == ::ma_device_type_capture || t == ::ma_device_type_duplex ||
        t == ::ma_device_type_loopback)
        r.capture = static_cast<uint32_t>(impl_->device.capture.internalSampleRate);
    return r;
}

bool HWAudioDevice::isRunning() const {
    // running_ tracks whether we started; device_lost is set by the
    // miniaudio notification callback on an unexpected stop. Both must hold
    // for the device to be considered live.
    return running_ && impl_ && !impl_->counters.device_lost.load(std::memory_order_relaxed);
}

bool HWAudioDevice::startCaptureOnly(RingBuffer& capture_ring,
                                      const HWAudioConfig& cfg) {
    if (running_) stop();
    impl_->stream_notice.clear();
    if (!impl_->context_inited && !init()) return false;
    // Zero the I/O counters while no callback can run: done after the
    // device starts, the two stores could straddle a callback and break the
    // events-after-frames ordering captureOverrunEvents() relies on.
    resetIoCounters();

    impl_->last_error.clear();
    impl_->frame_mode = false;
    impl_->tx_ring = nullptr;
    impl_->rx_ring = &capture_ring;
    impl_->requested_rate = cfg.sample_rate;

    // Without this the capture-only path opened the system default mic for
    // every stream, so two streams pointed at two different physical inputs
    // silently carried the same audio.
    ::ma_device_id* cap_id = nullptr;
    if (!resolveIdFromContext(impl_->context, cap_devices_, true,
                              captureSelection(cfg), &cap_id)) return false;

    ::ma_uint32 ch_attempts[] = {1, 2, 0};
    for (::ma_uint32 ch : ch_attempts) {
        ::ma_device_config config =
            ::ma_device_config_init(::ma_device_type_capture);
        config.sampleRate         = cfg.sample_rate;
        config.capture.format     = ::ma_format_f32;
        config.capture.channels   = ch;
        config.periodSizeInFrames = cfg.buffer_frames;
        config.dataCallback         = audio_callback;
        config.notificationCallback = device_notification_callback;
        config.pUserData          = impl_;
        if (cap_id) config.capture.pDeviceID = cap_id;

        if (::ma_device_init(&impl_->context, &config, &impl_->device) == MA_SUCCESS) {
            impl_->device_inited = true;
            if (::ma_device_start(&impl_->device) == MA_SUCCESS) {
                running_ = true;
                impl_->counters.device_lost.store(false, std::memory_order_relaxed);
                return true;
            }
            ::ma_device_uninit(&impl_->device);
            impl_->device_inited = false;
        }
    }
    return false;
}

std::vector<uint32_t> HWAudioDevice::supportedSampleRates(
        int playback_device, int capture_device) const
{
    HWAudioConfig sel;
    sel.playback_device = playback_device;
    sel.capture_device  = capture_device;
    return supportedSampleRates(sel);
}

DeviceRateChoice HWAudioDevice::resolveDeviceRate(const HWAudioConfig& sel,
                                                  uint32_t below) const
{
    DeviceCaps caps;
    if (!queryCaps(sel, caps)) {
        DeviceRateChoice c;
        c.message = "The audio devices could not be listed, so no automatic "
                    "sample rate can be chosen; pick a rate by hand.";
        return c;
    }
    DeviceRateChoice c = resolveAutomaticDeviceRate(
        caps, sel.playback_channels, sel.capture_channels, below);
    if (c.rate == 0) {
        // Say why a direction told nothing (a device that was not found or
        // would not answer), in the words of the layer that asked it.
        for (const DeviceDirectionCaps* d : {&caps.playback, &caps.capture}) {
            if (!d->queried && !d->error.empty()) c.message += " " + d->error;
        }
    }
    return c;
}

uint32_t HWAudioDevice::lastRequestedRate() const {
    return impl_ ? impl_->requested_rate : 0;
}

uint32_t HWAudioDevice::rerouteCount() const {
    return impl_ ? impl_->counters.reroute_count.load(std::memory_order_relaxed) : 0;
}

bool HWAudioDevice::queryCaps(const HWAudioConfig& sel, DeviceCaps& out, CapsAsk which) const
{
    out = DeviceCaps();
    if (!impl_ || !impl_->context_inited) return false;

    // Take a snapshot of the device list. The pointers returned by
    // ma_context_get_devices are owned by the context; the structs are not
    // mutated in place (ma_context_get_device_info writes back into the buffer
    // it is given, so nativeRatesOf() uses a local).
    ::ma_device_info* pb_infos = nullptr;
    ::ma_uint32 pb_count = 0;
    ::ma_device_info* cap_infos = nullptr;
    ::ma_uint32 cap_count = 0;
    if (::ma_context_get_devices(
            const_cast<::ma_context*>(&impl_->context),
            &pb_infos, &pb_count, &cap_infos, &cap_count) != MA_SUCCESS) {
        return false;
    }

    const bool wasapi = isWasapiBackend(*impl_);
    auto ask = [&](::ma_device_info* infos, ::ma_uint32 count,
                   const std::vector<AudioDeviceInfo>& cached,
                   const DevSelection& which, bool capture, uint16_t channels,
                   DeviceDirectionCaps& dir) {
        const char* label = capture ? "capture" : "playback";
        ::ma_device_id* id = nullptr;
        const DevLookup found =
            resolveDevice(cached, which, infos, count, label, &id);
        if (found == DevLookup::Missing) {
            dir.error = std::string("The chosen ") + label +
                        " device was not found, or its name is ambiguous.";
            return;
        }
        const ::ma_device_id* use_id = found == DevLookup::Found ? id : nullptr;
        if (wasapi) {
#if defined(_WIN32)
            std::vector<uint16_t> counts = {1, 2};
            if (channels != 0) counts.push_back(channels);
            wasapi::queryDirection(endpointIdOf(use_id),
                                   capture ? wasapi::Direction::Capture
                                           : wasapi::Direction::Playback,
                                   counts, dir);
#else
            (void)channels;
#endif
            return;
        }
        (void)channels;
        // A library platform: no exclusive mode, the native list is what a
        // shared open runs at.
        std::vector<uint32_t> rates;
        if (!nativeRatesOf(const_cast<::ma_context&>(impl_->context),
                           capture ? ::ma_device_type_capture
                                   : ::ma_device_type_playback,
                           use_id, rates)) {
            dir.error = std::string("The ") + label +
                        " device could not be described by the audio system.";
            return;
        }
        std::sort(rates.begin(), rates.end());
        rates.erase(std::unique(rates.begin(), rates.end()), rates.end());
        dir.queried = true;
        dir.exclusive_capable = false;
        dir.shared_rates = rates;
        if (!rates.empty()) dir.mix_rate = rates.back();
    };
    if (which != CapsAsk::CaptureOnly)
        ask(pb_infos, pb_count, pb_devices_, playbackSelection(sel), false,
            sel.playback_channels, out.playback);
    if (which != CapsAsk::PlaybackOnly)
        ask(cap_infos, cap_count, cap_devices_, captureSelection(sel), true,
            sel.capture_channels, out.capture);
    return true;
}

bool HWAudioDevice::nativeRates(const HWAudioConfig& sel,
                                std::vector<uint32_t>& pb_rates,
                                std::vector<uint32_t>& cap_rates) const
{
    pb_rates.clear();
    cap_rates.clear();
    DeviceCaps caps;
    if (!queryCaps(sel, caps)) return false;
    auto fill = [](const DeviceDirectionCaps& d, uint16_t channels,
                   std::vector<uint32_t>& sink) {
        if (!d.queried) return;
        if (d.exclusive_capable) {
            sink = exclusiveRatesFor(d, channels);
            // A shared open runs at the mix rate: it is a rate the device can
            // be opened at too.
            sink.insert(sink.end(), d.shared_rates.begin(), d.shared_rates.end());
        } else {
            sink = d.shared_rates;
        }
        std::sort(sink.begin(), sink.end());
        sink.erase(std::unique(sink.begin(), sink.end()), sink.end());
    };
    fill(caps.playback, sel.playback_channels, pb_rates);
    fill(caps.capture,  sel.capture_channels,  cap_rates);
    return true;
}

std::vector<uint32_t> HWAudioDevice::supportedSampleRates(
        const HWAudioConfig& sel) const
{
    std::vector<uint32_t> result;
    DeviceCaps caps;
    if (!queryCaps(sel, caps)) return result;
    if (!caps.playback.queried && !caps.capture.queried) return result;

    // What an explicit rate can open. WASAPI: a rate both directions accept in
    // exclusive mode at the selection's channel counts, and one the program
    // runs at; a direction that was asked and takes no such rate leaves
    // nothing to offer. A direction that was not asked, or a library
    // platform's direction with an empty list, does not limit the result.
    bool blocked = false;
    std::vector<uint32_t> pb_list, cap_list;
    std::vector<const std::vector<uint32_t>*> lists;
    auto listOf = [&](const DeviceDirectionCaps& d, uint16_t channels,
                      std::vector<uint32_t>& sink) {
        if (!d.queried) return;
        if (d.exclusive_capable) {
            for (uint32_t r : exclusiveRatesFor(d, channels))
                if (isSupportedSampleRate(r)) sink.push_back(r);
            if (sink.empty()) blocked = true;
        } else {
            sink = d.shared_rates;
        }
        if (!sink.empty()) lists.push_back(&sink);
    };
    listOf(caps.playback, sel.playback_channels, pb_list);
    listOf(caps.capture,  sel.capture_channels,  cap_list);
    if (blocked || lists.empty()) return result;

    // Intersection: rates supported by BOTH devices (so duplex works).
    result = *lists.front();
    for (size_t i = 1; i < lists.size(); ++i) {
        std::vector<uint32_t> keep;
        for (uint32_t r : result)
            if (std::find(lists[i]->begin(), lists[i]->end(), r) != lists[i]->end())
                keep.push_back(r);
        result = keep;
    }
    // De-dup + sort
    std::sort(result.begin(), result.end());
    result.erase(std::unique(result.begin(), result.end()), result.end());
    return result;
}

} // namespace gw

#endif // GW_ENABLE_AUDIO
