/**
 * @file wasapi_duplex.cpp
 * @brief WASAPI capability query and radio-path streams (see wasapi_duplex.hpp)
 *
 * Compiles to nothing unless GW_ENABLE_AUDIO is defined on Windows.
 */
#include "wasapi_duplex.hpp"

#if defined(GW_ENABLE_AUDIO) && defined(_WIN32)

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <initguid.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <functiondiscoverykeys_devpkey.h>
#include <ksmedia.h>
#include <avrt.h>

#include "sample_convert.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <exception>
#include <functional>
#include <future>
#include <mutex>
#include <thread>

namespace gw {
namespace wasapi {

namespace {

// The Windows Sound setting format of an endpoint (PKEY_AudioEngine_DeviceFormat).
DEFINE_PROPERTYKEY(PKEY_GwDeviceFormat, 0xf19f064d, 0x082c, 0x4e27, 0xbc, 0x73, 0x68, 0x82, 0xa1, 0xbb, 0x8e, 0x4c, 0);

/// Releases a COM interface in the destructor. No copy.
template <typename T>
class ComPtr {
public:
    ComPtr() = default;
    ~ComPtr() { reset(); }
    ComPtr(const ComPtr&) = delete;
    ComPtr& operator=(const ComPtr&) = delete;
    T* get() const { return p_; }
    T* operator->() const { return p_; }
    explicit operator bool() const { return p_ != nullptr; }
    /// Address for an out parameter; releases what is held first.
    T** put() { reset(); return &p_; }
    void** putVoid() { reset(); return reinterpret_cast<void**>(&p_); }
    void reset() { if (p_) { p_->Release(); p_ = nullptr; } }
private:
    T* p_ = nullptr;
};

/// Frees a CoTaskMemAlloc block in the destructor. No copy.
template <typename T>
class CoTaskMem {
public:
    CoTaskMem() = default;
    ~CoTaskMem() { reset(); }
    CoTaskMem(const CoTaskMem&) = delete;
    CoTaskMem& operator=(const CoTaskMem&) = delete;
    T* get() const { return p_; }
    T* operator->() const { return p_; }
    T** put() { reset(); return &p_; }
    void reset() { if (p_) { CoTaskMemFree(p_); p_ = nullptr; } }
private:
    T* p_ = nullptr;
};

std::string narrow(const wchar_t* w) {
    if (!w) return {};
    const int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    if (n <= 1) return {};
    std::string s(static_cast<size_t>(n - 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w, -1, &s[0], n, nullptr, nullptr);
    return s;
}

std::string hrText(HRESULT hr) {
    char b[32];
    std::snprintf(b, sizeof b, "0x%08lX", static_cast<unsigned long>(hr));
    return b;
}

const char* dirWord(Direction d) { return d == Direction::Playback ? "playback" : "capture"; }

/// Runs `fn` on a new thread that is in the multithreaded apartment, and
/// waits for it. An exception thrown by `fn` is caught and reported false.
bool runOnMtaThread(const std::function<void()>& fn) {
    bool ok = false;
    std::thread t([&fn, &ok] {
        const HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        const bool inited = SUCCEEDED(hr);
        try { fn(); ok = true; } catch (...) { ok = false; }
        if (inited) CoUninitialize();
    });
    t.join();
    return ok;
}

/// The endpoint by id, or the default (eConsole role) when the id is empty.
HRESULT openEndpoint(IMMDeviceEnumerator* en, const std::wstring& id, Direction dir, ComPtr<IMMDevice>& dev) {
    if (id.empty())
        return en->GetDefaultAudioEndpoint(dir == Direction::Playback ? eRender : eCapture, eConsole, dev.put());
    return en->GetDevice(id.c_str(), dev.put());
}

std::string friendlyName(IMMDevice* dev) {
    ComPtr<IPropertyStore> ps;
    if (FAILED(dev->OpenPropertyStore(STGM_READ, ps.put()))) return {};
    PROPVARIANT pv;
    PropVariantInit(&pv);
    std::string nm;
    if (SUCCEEDED(ps->GetValue(PKEY_Device_FriendlyName, &pv)) && pv.vt == VT_LPWSTR) nm = narrow(pv.pwszVal);
    PropVariantClear(&pv);
    return nm;
}

/// Channel count and mask of the endpoint's Windows Sound setting format;
/// 0 and 0 when it cannot be read.
void deviceFormatOf(IMMDevice* dev, uint16_t& channels, DWORD& mask) {
    channels = 0;
    mask = 0;
    ComPtr<IPropertyStore> ps;
    if (FAILED(dev->OpenPropertyStore(STGM_READ, ps.put()))) return;
    PROPVARIANT pv;
    PropVariantInit(&pv);
    if (SUCCEEDED(ps->GetValue(PKEY_GwDeviceFormat, &pv)) && pv.vt == VT_BLOB &&
        pv.blob.cbSize >= sizeof(WAVEFORMATEX) && pv.blob.pBlobData) {
        const WAVEFORMATEX* wf = reinterpret_cast<const WAVEFORMATEX*>(pv.blob.pBlobData);
        channels = wf->nChannels;
        if (wf->wFormatTag == WAVE_FORMAT_EXTENSIBLE && pv.blob.cbSize >= sizeof(WAVEFORMATEXTENSIBLE))
            mask = reinterpret_cast<const WAVEFORMATEXTENSIBLE*>(wf)->dwChannelMask;
    }
    PropVariantClear(&pv);
}

/// Channel mask for `channels`: the device format's mask when its count
/// matches, else the standard layout for 1, 2, 4, 6, and 8, else the lowest
/// `channels` bits.
DWORD channelMaskFor(uint16_t channels, uint16_t device_channels, DWORD device_mask) {
    if (channels == device_channels && device_mask != 0) return device_mask;
    switch (channels) {
        case 1: return SPEAKER_FRONT_CENTER;
        case 2: return SPEAKER_FRONT_LEFT | SPEAKER_FRONT_RIGHT;
        case 4: return KSAUDIO_SPEAKER_QUAD;
        case 6: return KSAUDIO_SPEAKER_5POINT1;
        case 8: return KSAUDIO_SPEAKER_7POINT1_SURROUND;
        default: break;
    }
    if (channels >= 32) return 0xFFFFFFFFu;
    return (1u << channels) - 1u;
}

/// The WAVEFORMATEXTENSIBLE of one driver format: wBitsPerSample is the
/// container, wValidBitsPerSample the data bits (S24in32 is a 32 bit
/// container with 24 valid bits, left-justified).
WAVEFORMATEXTENSIBLE makeFormat(uint32_t rate, uint16_t channels, DeviceSampleFormat f, DWORD mask) {
    WORD container = 0, valid = 0;
    bool flt = false;
    switch (f) {
        case DeviceSampleFormat::S16:     container = 16; valid = 16; break;
        case DeviceSampleFormat::S24:     container = 24; valid = 24; break;
        case DeviceSampleFormat::S24in32: container = 32; valid = 24; break;
        case DeviceSampleFormat::S32:     container = 32; valid = 32; break;
        case DeviceSampleFormat::F32:     container = 32; valid = 32; flt = true; break;
        case DeviceSampleFormat::None:    break;
    }
    WAVEFORMATEXTENSIBLE wf{};
    wf.Format.wFormatTag = WAVE_FORMAT_EXTENSIBLE;
    wf.Format.nChannels = channels;
    wf.Format.nSamplesPerSec = rate;
    wf.Format.wBitsPerSample = container;
    wf.Format.nBlockAlign = static_cast<WORD>(channels * container / 8);
    wf.Format.nAvgBytesPerSec = rate * wf.Format.nBlockAlign;
    wf.Format.cbSize = sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX);
    wf.Samples.wValidBitsPerSample = valid;
    wf.dwChannelMask = mask;
    wf.SubFormat = flt ? KSDATAFORMAT_SUBTYPE_IEEE_FLOAT : KSDATAFORMAT_SUBTYPE_PCM;
    return wf;
}

const DeviceSampleFormat kFormats[] = {DeviceSampleFormat::S16, DeviceSampleFormat::S24,
                                       DeviceSampleFormat::S24in32, DeviceSampleFormat::S32,
                                       DeviceSampleFormat::F32};

const uint32_t kProbeRates[] = {44100, 48000, 88200, 96000, 176400, 192000, 352800, 384000, 705600, 768000};

/// One uncached query on the calling (MTA) thread.
bool queryNow(const std::wstring& id, Direction dir, const std::vector<uint16_t>& channel_counts,
              DeviceDirectionCaps& out) {
    out = DeviceDirectionCaps{};
    out.exclusive_capable = true;
    ComPtr<IMMDeviceEnumerator> en;
    HRESULT hr = CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL,
                                  __uuidof(IMMDeviceEnumerator), en.putVoid());
    if (FAILED(hr)) {
        out.error = std::string("The Windows audio device enumerator could not be created (HRESULT ") + hrText(hr) + ").";
        return false;
    }
    ComPtr<IMMDevice> dev;
    hr = openEndpoint(en.get(), id, dir, dev);
    if (FAILED(hr)) {
        out.error = std::string("The ") + dirWord(dir) + " device " +
                    (id.empty() ? std::string("(system default)") : "'" + narrow(id.c_str()) + "'") +
                    " could not be found (HRESULT " + hrText(hr) + ").";
        return false;
    }
    const std::string name = friendlyName(dev.get());
    const std::string what = std::string("The ") + dirWord(dir) + " device '" + (name.empty() ? "?" : name) + "'";
    DWORD dmask = 0;
    deviceFormatOf(dev.get(), out.device_channels, dmask);

    ComPtr<IAudioClient> client;
    hr = dev->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, client.putVoid());
    if (FAILED(hr)) {
        out.error = what + " could not be opened to ask its formats (HRESULT " + hrText(hr) + ").";
        return false;
    }
    CoTaskMem<WAVEFORMATEX> mix;
    hr = client->GetMixFormat(mix.put());
    if (FAILED(hr) || !mix.get()) {
        out.error = what + " did not report its shared-mode format (HRESULT " + hrText(hr) + ").";
        return false;
    }
    out.mix_rate = mix->nSamplesPerSec;
    out.mix_channels = mix->nChannels;
    out.shared_rates = {out.mix_rate};

    std::vector<uint16_t> chans;
    for (uint16_t c : channel_counts) if (c > 0) chans.push_back(c);
    if (out.device_channels > 0) chans.push_back(out.device_channels);
    std::sort(chans.begin(), chans.end());
    chans.erase(std::unique(chans.begin(), chans.end()), chans.end());

    for (uint32_t rate : kProbeRates) {
        for (uint16_t ch : chans) {
            uint32_t bits = 0;
            const DWORD mask = channelMaskFor(ch, out.device_channels, dmask);
            for (DeviceSampleFormat f : kFormats) {
                WAVEFORMATEXTENSIBLE wf = makeFormat(rate, ch, f, mask);
                if (client->IsFormatSupported(AUDCLNT_SHAREMODE_EXCLUSIVE, &wf.Format, nullptr) == S_OK)
                    bits |= formatBit(f);
            }
            if (bits != 0) {
                DeviceRateCaps rc;
                rc.rate = rate;
                rc.channels = ch;
                rc.formats = bits;
                out.exclusive.push_back(rc);
            }
        }
    }
    // Rates ascend in kProbeRates and channels ascend inside each, so the list
    // is already sorted by rate then channels with no duplicates.
    out.queried = true;
    if (out.exclusive.empty())
        out.error = what + " accepts no sample rate the program uses in exclusive mode; only the Windows shared-mode format (" +
                    std::to_string(out.mix_rate) + " Hz) is available.";
    return true;
}

struct CacheEntry {
    std::string key;
    std::chrono::steady_clock::time_point when;
    bool ok = false;
    DeviceDirectionCaps caps;
};

std::mutex g_cache_mutex;
std::vector<CacheEntry> g_cache;
constexpr std::chrono::seconds kCacheLife{2};

} // namespace

bool queryDirection(const std::wstring& endpoint_id, Direction dir,
                    const std::vector<uint16_t>& channel_counts, DeviceDirectionCaps& out) {
    std::vector<uint16_t> chans = channel_counts;
    std::sort(chans.begin(), chans.end());
    chans.erase(std::unique(chans.begin(), chans.end()), chans.end());
    std::string key = narrow(endpoint_id.c_str());
    key += dir == Direction::Playback ? "|p|" : "|c|";
    for (uint16_t c : chans) { key += std::to_string(c); key += ','; }

    const auto now = std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lk(g_cache_mutex);
        g_cache.erase(std::remove_if(g_cache.begin(), g_cache.end(),
                                     [&](const CacheEntry& e) { return now - e.when > kCacheLife; }),
                      g_cache.end());
        for (const CacheEntry& e : g_cache)
            if (e.key == key) { out = e.caps; return e.ok; }
    }

    DeviceDirectionCaps result;
    bool ok = false;
    const bool ran = runOnMtaThread([&] { ok = queryNow(endpoint_id, dir, chans, result); });
    if (!ran) {
        result = DeviceDirectionCaps{};
        result.exclusive_capable = true;
        result.error = std::string("Asking the ") + dirWord(dir) + " device for its formats failed unexpectedly.";
        ok = false;
    }
    {
        std::lock_guard<std::mutex> lk(g_cache_mutex);
        CacheEntry e;
        e.key = key;
        e.when = std::chrono::steady_clock::now();
        e.ok = ok;
        e.caps = result;
        g_cache.push_back(std::move(e));
    }
    out = result;
    return ok;
}

namespace {

/// Endpoint notifications for one Duplex. Touches atomics only. A default
/// device change in a direction opened as the system default counts a
/// reroute (the stream stays on its endpoint); a state change of one of the
/// two opened endpoints away from active marks the device lost.
class Notifications final : public IMMNotificationClient {
public:
    Notifications(IoCounters& counters, std::wstring playback_id, std::wstring capture_id,
                  bool playback_was_default, bool capture_was_default)
        : counters_(counters), playback_id_(std::move(playback_id)), capture_id_(std::move(capture_id)),
          playback_default_(playback_was_default), capture_default_(capture_was_default) {}

    ULONG STDMETHODCALLTYPE AddRef() override { return static_cast<ULONG>(++refs_); }
    ULONG STDMETHODCALLTYPE Release() override {
        const ULONG n = static_cast<ULONG>(--refs_);
        if (n == 0) delete this;
        return n;
    }
    HRESULT STDMETHODCALLTYPE QueryInterface(REFIID riid, void** ppv) override {
        if (!ppv) return E_POINTER;
        if (riid == __uuidof(IUnknown) || riid == __uuidof(IMMNotificationClient)) {
            *ppv = static_cast<IMMNotificationClient*>(this);
            AddRef();
            return S_OK;
        }
        *ppv = nullptr;
        return E_NOINTERFACE;
    }

    HRESULT STDMETHODCALLTYPE OnDeviceStateChanged(LPCWSTR id, DWORD state) override {
        if (state != DEVICE_STATE_ACTIVE && id &&
            ((!playback_id_.empty() && playback_id_ == id) || (!capture_id_.empty() && capture_id_ == id)))
            counters_.device_lost.store(true, std::memory_order_release);
        return S_OK;
    }
    HRESULT STDMETHODCALLTYPE OnDefaultDeviceChanged(EDataFlow flow, ERole role, LPCWSTR) override {
        if (role != eConsole) return S_OK;
        if ((flow == eRender && playback_default_) || (flow == eCapture && capture_default_))
            counters_.reroute_count.fetch_add(1, std::memory_order_acq_rel);
        return S_OK;
    }
    HRESULT STDMETHODCALLTYPE OnDeviceAdded(LPCWSTR) override { return S_OK; }
    HRESULT STDMETHODCALLTYPE OnDeviceRemoved(LPCWSTR) override { return S_OK; }
    HRESULT STDMETHODCALLTYPE OnPropertyValueChanged(LPCWSTR, const PROPERTYKEY) override { return S_OK; }

private:
    std::atomic<long> refs_{1};
    IoCounters& counters_;
    std::wstring playback_id_, capture_id_;
    bool playback_default_, capture_default_;
};

} // namespace

// ---------------------------------------------------------------------------
// Streams
// ---------------------------------------------------------------------------
namespace {

REFERENCE_TIME framesToHns(uint32_t frames, uint32_t rate) {
    return static_cast<REFERENCE_TIME>(10000.0 * 1000.0 / static_cast<double>(rate) * static_cast<double>(frames) + 0.5);
}

/// A short reason for an HRESULT of Initialize or IsFormatSupported.
std::string reasonFor(HRESULT hr) {
    switch (hr) {
        case AUDCLNT_E_UNSUPPORTED_FORMAT:
            return "the driver does not accept that rate, channel count, and format";
        case AUDCLNT_E_DEVICE_IN_USE:
            return "another program is using it";
        case AUDCLNT_E_EXCLUSIVE_MODE_NOT_ALLOWED:
            return "exclusive control is turned off in the device's Advanced properties";
        case AUDCLNT_E_BUFFER_SIZE_ERROR:
            return "the buffer size was refused";
        case AUDCLNT_E_INVALID_DEVICE_PERIOD:
            return "the driver refused the buffer period";
        case AUDCLNT_E_BUFFER_SIZE_NOT_ALIGNED:
            return "the driver refused the buffer size alignment";
        default:
            return std::string("Windows error ") + hrText(hr);
    }
}

HRESULT activateClient(IMMDevice* dev, ComPtr<IAudioClient>& c) {
    return dev->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, c.putVoid());
}

/// One direction of the radio path. Created by Duplex::start; its thread owns
/// every COM pointer in it and releases them before it exits.
struct Stream {
    Direction dir = Direction::Playback;
    bool active = false;
    OpenRequest req;
    RingBuffer* ring = nullptr;
    OpenResult result;
    std::string name;        ///< friendly name of the endpoint
    std::string error;       ///< one sentence when the open or the start failed
    std::wstring id;         ///< resolved endpoint id
    bool is_default = false; ///< opened as the system default
    HANDLE buffer_event = nullptr;
    ComPtr<IMMDevice> dev;
    ComPtr<IAudioClient> client;
    ComPtr<IAudioRenderClient> render;
    ComPtr<IAudioCaptureClient> capture;
    bool exclusive = false;
    UINT32 buf_frames = 0;
    uint16_t channels = 0;
    DeviceSampleFormat fmt = DeviceSampleFormat::None;
    std::vector<float> fbuf;   ///< buf_frames * channels, allocated at open
    std::vector<float> mono;   ///< buf_frames, for the mono layouts
    std::thread th;
    std::promise<bool> opened;
    std::promise<bool> started;
};

std::string whoIs(const Stream& s) {
    return std::string("The ") + dirWord(s.dir) + " device '" + (s.name.empty() ? "?" : s.name) + "'";
}

/// After a successful Initialize: event, buffer size, service, scratch.
HRESULT finishOpen(Stream& s) {
    HRESULT hr = s.client->SetEventHandle(s.buffer_event);
    if (FAILED(hr)) return hr;
    hr = s.client->GetBufferSize(&s.buf_frames);
    if (FAILED(hr)) return hr;
    if (s.dir == Direction::Playback) hr = s.client->GetService(__uuidof(IAudioRenderClient), s.render.putVoid());
    else hr = s.client->GetService(__uuidof(IAudioCaptureClient), s.capture.putVoid());
    if (FAILED(hr)) return hr;
    s.fbuf.assign(static_cast<size_t>(s.buf_frames) * s.channels, 0.f);
    s.mono.assign(s.buf_frames, 0.f);
    return S_OK;
}

/// Exclusive, event driven. `why` gets a reason fragment on failure.
HRESULT openExclusive(Stream& s, DWORD dmask, uint16_t dch, std::string& why) {
    const OpenRequest& r = s.req;
    std::vector<uint16_t> cands;
    if (r.channels != 0) {
        cands.push_back(r.channels);
    } else {
        cands = {1, 2};
        if (dch > 2) cands.push_back(dch);
    }
    ComPtr<IAudioClient> probe;
    HRESULT hr = activateClient(s.dev.get(), probe);
    if (FAILED(hr)) { why = "it could not be opened (" + hrText(hr) + ")"; return hr; }

    static const DeviceSampleFormat pref[] = {DeviceSampleFormat::F32, DeviceSampleFormat::S32,
                                              DeviceSampleFormat::S24in32, DeviceSampleFormat::S24,
                                              DeviceSampleFormat::S16};
    bool found = false;
    uint16_t ch = 0;
    DeviceSampleFormat fmt = DeviceSampleFormat::None;
    WAVEFORMATEXTENSIBLE wf{};
    for (size_t ci = 0; ci < cands.size() && !found; ++ci) {
        const DWORD mask = channelMaskFor(cands[ci], dch, dmask);
        for (DeviceSampleFormat f : pref) {
            WAVEFORMATEXTENSIBLE t = makeFormat(r.rate, cands[ci], f, mask);
            if (probe->IsFormatSupported(AUDCLNT_SHAREMODE_EXCLUSIVE, &t.Format, nullptr) == S_OK) {
                found = true; ch = cands[ci]; fmt = f; wf = t;
                break;
            }
        }
    }
    if (!found) {
        why = "it does not accept " + std::to_string(r.rate) + " Hz in exclusive mode with " +
              (r.channels != 0 ? std::to_string(r.channels) : std::string("1, 2, or its own number of")) +
              " channel(s) in any sample format";
        return AUDCLNT_E_UNSUPPORTED_FORMAT;
    }
    REFERENCE_TIME def = 0, mn = 0;
    probe->GetDevicePeriod(&def, &mn);
    probe.reset();
    REFERENCE_TIME hns = std::max<REFERENCE_TIME>(def, framesToHns(r.min_period_frames, r.rate));

    auto tryInit = [&](REFERENCE_TIME h) -> HRESULT {
        s.client.reset();
        const HRESULT a = activateClient(s.dev.get(), s.client);
        if (FAILED(a)) return a;
        return s.client->Initialize(AUDCLNT_SHAREMODE_EXCLUSIVE, AUDCLNT_STREAMFLAGS_EVENTCALLBACK, h, h,
                                    &wf.Format, nullptr);
    };
    hr = tryInit(hns);
    bool period_retry = false, align_retry = false;
    for (;;) {
        if (hr == AUDCLNT_E_INVALID_DEVICE_PERIOD && !period_retry && hns != def) {
            // Never below the device's period: retry at the default exactly.
            period_retry = true;
            hns = def;
            hr = tryInit(hns);
            continue;
        }
        if (hr == AUDCLNT_E_BUFFER_SIZE_NOT_ALIGNED && !align_retry) {
            // The documented recovery: the size the driver wants, release,
            // activate a new client, Initialize again.
            align_retry = true;
            UINT32 n = 0;
            if (s.client) s.client->GetBufferSize(&n);
            if (n == 0) break;
            hns = framesToHns(n, r.rate);
            hr = tryInit(hns);
            continue;
        }
        break;
    }
    if (FAILED(hr)) { why = reasonFor(hr); return hr; }
    s.channels = ch;
    s.fmt = fmt;
    s.exclusive = true;
    hr = finishOpen(s);
    if (FAILED(hr)) { why = "its stream could not be set up (" + hrText(hr) + ")"; return hr; }
    s.result.mode = DeviceStreamMode::Exclusive;
    s.result.format = fmt;
    s.result.device_rate = r.rate;
    s.result.channels = ch;
    s.result.period_frames = s.buf_frames;
    s.result.converted = false;
    return S_OK;
}

/// Shared, event driven, float at the mix channel count; Windows converts the
/// rate when it differs from the mix rate. `why` gets a sentence fragment.
HRESULT openShared(Stream& s, std::string& why) {
    const OpenRequest& r = s.req;
    s.client.reset();
    HRESULT hr = activateClient(s.dev.get(), s.client);
    if (FAILED(hr)) { why = "it could not be opened (" + hrText(hr) + ")"; return hr; }
    CoTaskMem<WAVEFORMATEX> mix;
    hr = s.client->GetMixFormat(mix.put());
    if (FAILED(hr) || !mix.get()) { why = "it did not report its shared-mode format (" + hrText(hr) + ")"; return FAILED(hr) ? hr : E_FAIL; }
    const uint16_t mc = mix->nChannels;
    const uint32_t mix_rate = mix->nSamplesPerSec;
    DWORD mmask = 0;
    if (mix->wFormatTag == WAVE_FORMAT_EXTENSIBLE && mix->cbSize >= 22)
        mmask = reinterpret_cast<const WAVEFORMATEXTENSIBLE*>(mix.get())->dwChannelMask;
    if (mmask == 0) mmask = channelMaskFor(mc, 0, 0);
    if (r.layout == RingLayout::WholeFrames && r.channels != mc) {
        why = "it runs with " + std::to_string(mc) + " channels in the Windows shared mode and the audio system would convert between them and the " +
              std::to_string(r.channels) + " requested. Set the device's format to " + std::to_string(r.channels) +
              " channels in the system's sound settings, or choose another device";
        return E_INVALIDARG;
    }
    s.channels = mc;
    s.fmt = DeviceSampleFormat::F32;
    s.exclusive = false;
    WAVEFORMATEXTENSIBLE wf = makeFormat(r.rate, mc, DeviceSampleFormat::F32, mmask);
    DWORD flags = AUDCLNT_STREAMFLAGS_EVENTCALLBACK;
    const bool converted = mix_rate != r.rate;
    if (converted) flags |= AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM | AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY;
    hr = s.client->Initialize(AUDCLNT_SHAREMODE_SHARED, flags, 0, 0, &wf.Format, nullptr);
    if (FAILED(hr)) { why = reasonFor(hr); return hr; }
    hr = finishOpen(s);
    if (FAILED(hr)) { why = "its stream could not be set up (" + hrText(hr) + ")"; return hr; }
    REFERENCE_TIME def = 0, mn = 0;
    s.client->GetDevicePeriod(&def, &mn);
    s.result.mode = DeviceStreamMode::Shared;
    s.result.format = DeviceSampleFormat::F32;
    s.result.device_rate = converted ? mix_rate : r.rate;
    s.result.channels = mc;
    s.result.period_frames = static_cast<uint32_t>(static_cast<double>(def) * r.rate / 1.0e7 + 0.5);
    s.result.converted = converted;
    return S_OK;
}

/// Endpoint, then exclusive or shared per policy. On false s.error is the sentence.
bool openStream(Stream& s, IMMDeviceEnumerator* en) {
    s.result = OpenResult{};
    const OpenRequest& r = s.req;
    HRESULT hr = openEndpoint(en, r.endpoint_id, s.dir, s.dev);
    if (FAILED(hr)) {
        s.error = std::string("The ") + dirWord(s.dir) + " device " +
                  (r.endpoint_id.empty() ? std::string("(system default)") : "'" + narrow(r.endpoint_id.c_str()) + "'") +
                  " could not be found (HRESULT " + hrText(hr) + ").";
        return false;
    }
    s.name = friendlyName(s.dev.get());
    {
        LPWSTR p = nullptr;
        if (SUCCEEDED(s.dev->GetId(&p)) && p) s.id = p;
        if (p) CoTaskMemFree(p);
    }
    s.is_default = r.endpoint_id.empty();
    uint16_t dch = 0;
    DWORD dmask = 0;
    deviceFormatOf(s.dev.get(), dch, dmask);

    HRESULT xhr = S_OK;
    std::string why;
    if (r.policy != DeviceStreamPolicy::SharedOnly) {
        xhr = openExclusive(s, dmask, dch, why);
        if (SUCCEEDED(xhr)) return true;
        const bool refused = xhr == AUDCLNT_E_DEVICE_IN_USE || xhr == AUDCLNT_E_EXCLUSIVE_MODE_NOT_ALLOWED;
        if (refused) {
            const std::string refusal = std::string("Windows refused exclusive use of the ") + dirWord(s.dir) +
                                        " device '" + s.name + "': " + why + ".";
            if (r.policy == DeviceStreamPolicy::ExclusiveOnly) {
                s.error = refusal + " Choose Automatic to allow shared mode, or allow exclusive control in the device's Advanced properties.";
                return false;
            }
            s.result.exclusive_refusal = refusal;
        } else {
            s.error = whoIs(s) + " cannot be opened in exclusive mode at " + std::to_string(r.rate) + " Hz: " + why + ".";
            return false;
        }
        s.render.reset();
        s.capture.reset();
    }
    const std::string refusal = s.result.exclusive_refusal;
    hr = openShared(s, why);
    if (FAILED(hr)) {
        if (xhr == AUDCLNT_E_DEVICE_IN_USE)
            s.error = whoIs(s) + " cannot be opened: another program holds it in exclusive mode.";
        else
            s.error = whoIs(s) + " cannot be opened in shared mode at " + std::to_string(r.rate) + " Hz: " + why + ".";
        return false;
    }
    s.result.exclusive_refusal = refusal;
    return true;
}

/// Fill one playback buffer of `frames` frames from the ring.
/// False on a device error (device_lost is set).
bool fillPlayback(Stream& s, IoCounters& c, UINT32 frames) {
    BYTE* p = nullptr;
    const HRESULT hr = s.render->GetBuffer(frames, &p);
    if (FAILED(hr)) {
        c.device_lost.store(true, std::memory_order_release);
        return false;
    }
    const uint32_t ch = s.channels;
    size_t got = 0;
    if (s.req.layout == RingLayout::MonoBroadcast) {
        got = s.ring->read(s.mono.data(), frames);
        for (size_t f = got; f < frames; ++f) s.mono[f] = 0.f;
        for (size_t f = 0; f < frames; ++f) {
            const float v = s.mono[f];
            for (uint32_t k = 0; k < ch; ++k) s.fbuf[f * ch + k] = v;
        }
    } else {
        got = ringReadWholeFrames(*s.ring, s.fbuf.data(), frames, ch);
    }
    if (got < frames) c.playback_underrun_frames.fetch_add(frames - got, std::memory_order_relaxed);
    const size_t clipped = floatToDevice(s.fbuf.data(), static_cast<size_t>(frames) * ch, s.fmt, p);
    if (clipped > 0) c.playback_clipped.fetch_add(clipped, std::memory_order_relaxed);
    s.render->ReleaseBuffer(frames, 0);
    c.playback_frames.fetch_add(frames, std::memory_order_relaxed);
    return true;
}

void playbackLoop(Stream& s, IoCounters& c, HANDLE stop) {
    HANDLE h[2] = {s.buffer_event, stop};
    for (;;) {
        const DWORD w = WaitForMultipleObjects(2, h, FALSE, 2000);
        if (w == WAIT_OBJECT_0 + 1) return;
        if (w != WAIT_OBJECT_0) {  // timeout or a wait failure: the driver stopped delivering events
            c.device_lost.store(true, std::memory_order_release);
            return;
        }
        UINT32 frames = s.buf_frames;
        if (!s.exclusive) {
            UINT32 pad = 0;
            const HRESULT hr = s.client->GetCurrentPadding(&pad);
            if (FAILED(hr)) { c.device_lost.store(true, std::memory_order_release); return; }
            frames = s.buf_frames > pad ? s.buf_frames - pad : 0;
            if (frames == 0) continue;
        }
        if (!fillPlayback(s, c, frames)) return;
    }
}

/// Take every packet the device holds. False on a device error.
bool drainCapture(Stream& s, IoCounters& c, bool& have_expected, uint64_t& expected, bool& first, int& buf_errors) {
    const uint32_t ch = s.channels;
    for (;;) {
        BYTE* p = nullptr;
        UINT32 n = 0;
        DWORD flags = 0;
        UINT64 devpos = 0;
        const HRESULT hr = s.capture->GetBuffer(&p, &n, &flags, &devpos, nullptr);
        if (hr == AUDCLNT_S_BUFFER_EMPTY) { buf_errors = 0; return true; }
        if (hr == AUDCLNT_E_BUFFER_ERROR && s.exclusive) {
            // No packet this pass; repeated errors mean the stream is dead.
            if (++buf_errors >= 8) { c.device_lost.store(true, std::memory_order_release); return false; }
            return true;
        }
        if (FAILED(hr)) { c.device_lost.store(true, std::memory_order_release); return false; }
        buf_errors = 0;
        if (n == 0) { s.capture->ReleaseBuffer(0); return true; }

        // Frames the device dropped before this packet, from its position.
        // In shared mode with conversion the position counts the engine's
        // frames, so only the flag is used there.
        bool counted = false;
        const bool use_pos = s.exclusive || !s.result.converted;
        if (use_pos && have_expected && devpos > expected) {
            const uint64_t missing = devpos - expected;
            c.capture_overrun_frames.fetch_add(missing, std::memory_order_relaxed);
            c.capture_frames.fetch_add(missing, std::memory_order_relaxed);
            c.capture_overrun_events.fetch_add(1, std::memory_order_release);
            counted = true;
        }
        if (!counted && !first && (flags & AUDCLNT_BUFFERFLAGS_DATA_DISCONTINUITY) != 0)
            c.capture_overrun_events.fetch_add(1, std::memory_order_release);
        first = false;

        const bool silent = (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0;
        const size_t bpf = bytesPerSample(s.fmt) * ch;
        uint64_t lost = 0;
        UINT32 done = 0;
        while (done < n) {
            const UINT32 take = std::min<UINT32>(n - done, s.buf_frames);
            const size_t samples = static_cast<size_t>(take) * ch;
            if (silent) std::fill(s.fbuf.begin(), s.fbuf.begin() + static_cast<std::ptrdiff_t>(samples), 0.f);
            else deviceToFloat(p + static_cast<size_t>(done) * bpf, samples, s.fmt, s.fbuf.data());
            size_t wrote = 0;
            if (s.req.layout == RingLayout::MonoAverage) {
                const float inv = 1.f / static_cast<float>(ch);
                for (size_t f = 0; f < take; ++f) {
                    float sum = 0.f;
                    for (uint32_t k = 0; k < ch; ++k) sum += s.fbuf[f * ch + k];
                    s.mono[f] = sum * inv;
                }
                wrote = s.ring->write(s.mono.data(), take);
            } else {
                wrote = ringWriteWholeFrames(*s.ring, s.fbuf.data(), take, ch);
            }
            if (wrote < take) lost += take - wrote;
            done += take;
        }
        if (lost > 0) {
            c.capture_overrun_frames.fetch_add(lost, std::memory_order_relaxed);
            c.capture_overrun_events.fetch_add(1, std::memory_order_release);
        }
        c.capture_frames.fetch_add(n, std::memory_order_relaxed);
        s.capture->ReleaseBuffer(n);
        expected = devpos + n;
        have_expected = true;
    }
}

void captureLoop(Stream& s, IoCounters& c, HANDLE stop) {
    HANDLE h[2] = {s.buffer_event, stop};
    bool have_expected = false, first = true;
    uint64_t expected = 0;
    int buf_errors = 0;
    for (;;) {
        const DWORD w = WaitForMultipleObjects(2, h, FALSE, 2000);
        if (w == WAIT_OBJECT_0 + 1) return;
        if (w != WAIT_OBJECT_0) {
            c.device_lost.store(true, std::memory_order_release);
            return;
        }
        if (!drainCapture(s, c, have_expected, expected, first, buf_errors)) return;
    }
}

struct Ctx {
    IoCounters* counters = nullptr;
    HANDLE stop = nullptr;
    HANDLE go_play = nullptr;
    HANDLE go_cap = nullptr;
    Stream play;
    Stream cap;
};

/// The thread of one direction: MMCSS, COM, open, report, wait for go, run.
void runStream(Ctx* ctx, Stream* sp, HANDLE go, bool notifier_owner) {
    Stream& s = *sp;
    IoCounters& c = *ctx->counters;
    const HRESULT cohr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    DWORD task_index = 0;
    HANDLE task = AvSetMmThreadCharacteristicsW(L"Pro Audio", &task_index);
    const bool mmcss = task != nullptr;
    if (!mmcss) SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    bool opened_set = false, started_set = false;
    ComPtr<IMMDeviceEnumerator> en;
    ComPtr<IMMNotificationClient> notif_holder;
    bool registered = false;
    bool client_started = false;
    try {
        if (FAILED(cohr)) {
            s.error = std::string("Windows audio could not be initialized for the ") + dirWord(s.dir) + " thread (" + hrText(cohr) + ").";
        } else {
            s.buffer_event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
            const HRESULT ehr = CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL,
                                                 __uuidof(IMMDeviceEnumerator), en.putVoid());
            if (!s.buffer_event || FAILED(ehr))
                s.error = std::string("The Windows audio device enumerator could not be created for the ") + dirWord(s.dir) + " thread.";
            else if (openStream(s, en.get()))
                s.result.mmcss = mmcss;
        }
        const bool ok = s.error.empty() && s.client;
        s.opened.set_value(ok);
        opened_set = true;
        if (ok) {
            HANDLE gs[2] = {go, ctx->stop};
            if (WaitForMultipleObjects(2, gs, FALSE, INFINITE) == WAIT_OBJECT_0) {
                if (notifier_owner) {
                    IMMNotificationClient* nc = new Notifications(
                        c, ctx->play.active ? ctx->play.id : std::wstring(),
                        ctx->cap.active ? ctx->cap.id : std::wstring(),
                        ctx->play.active && ctx->play.is_default, ctx->cap.active && ctx->cap.is_default);
                    if (SUCCEEDED(en->RegisterEndpointNotificationCallback(nc))) {
                        *notif_holder.put() = nc;
                        registered = true;
                    } else {
                        nc->Release();
                    }
                }
                bool go_ok = true;
                if (s.dir == Direction::Playback) {
                    // First buffer filled before the stream starts.
                    UINT32 frames = s.buf_frames;
                    if (!s.exclusive) {
                        UINT32 pad = 0;
                        s.client->GetCurrentPadding(&pad);
                        frames = s.buf_frames > pad ? s.buf_frames - pad : 0;
                    }
                    if (frames > 0) go_ok = fillPlayback(s, c, frames);
                }
                const HRESULT shr = go_ok ? s.client->Start() : E_FAIL;
                if (FAILED(shr)) {
                    s.error = whoIs(s) + " could not be started (" + hrText(shr) + ").";
                    s.started.set_value(false);
                    started_set = true;
                } else {
                    client_started = true;
                    s.started.set_value(true);
                    started_set = true;
                    if (s.dir == Direction::Playback) playbackLoop(s, c, ctx->stop);
                    else captureLoop(s, c, ctx->stop);
                }
            }
        }
    } catch (...) {
        s.error = whoIs(s) + " failed unexpectedly.";
        c.device_lost.store(true, std::memory_order_release);
        if (!opened_set) s.opened.set_value(false);
        else if (!started_set) s.started.set_value(false);
    }
    if (client_started && s.client) s.client->Stop();
    if (registered && en) en->UnregisterEndpointNotificationCallback(notif_holder.get());
    notif_holder.reset();
    s.render.reset();
    s.capture.reset();
    s.client.reset();
    s.dev.reset();
    en.reset();
    if (s.buffer_event) { CloseHandle(s.buffer_event); s.buffer_event = nullptr; }
    if (task) AvRevertMmThreadCharacteristics(task);
    if (SUCCEEDED(cohr)) CoUninitialize();
}

} // namespace

struct Duplex::Impl {
    Ctx ctx;
    bool active = false;
};

Duplex::Duplex(IoCounters& counters) : impl_(new Impl) { impl_->ctx.counters = &counters; }

Duplex::~Duplex() { stop(); }

const OpenResult& Duplex::playback() const { return impl_->ctx.play.result; }
const OpenResult& Duplex::capture() const { return impl_->ctx.cap.result; }

void Duplex::stop() {
    Ctx& x = impl_->ctx;
    if (x.stop) SetEvent(x.stop);
    if (x.play.th.joinable()) x.play.th.join();
    if (x.cap.th.joinable()) x.cap.th.join();
    if (x.stop) { CloseHandle(x.stop); x.stop = nullptr; }
    if (x.go_play) { CloseHandle(x.go_play); x.go_play = nullptr; }
    if (x.go_cap) { CloseHandle(x.go_cap); x.go_cap = nullptr; }
    impl_->active = false;
}

bool Duplex::start(const OpenRequest* playback, RingBuffer* tx_ring,
                   const OpenRequest* capture, RingBuffer* rx_ring, std::string& error) {
    stop();
    Ctx& x = impl_->ctx;
    x.play.error.clear(); x.cap.error.clear();
    x.play.result = OpenResult{}; x.cap.result = OpenResult{};
    x.play.active = playback != nullptr;
    x.cap.active = capture != nullptr;
    if (!x.play.active && !x.cap.active) { error = "No audio direction was requested."; return false; }
    if (x.play.active && (!tx_ring || playback->rate == 0)) { error = "The playback stream needs a ring and a sample rate."; return false; }
    if (x.cap.active && (!rx_ring || capture->rate == 0)) { error = "The capture stream needs a ring and a sample rate."; return false; }
    if (x.play.active) { x.play.req = *playback; x.play.ring = tx_ring; x.play.dir = Direction::Playback; }
    if (x.cap.active)  { x.cap.req = *capture;   x.cap.ring = rx_ring;   x.cap.dir = Direction::Capture; }
    x.play.opened = std::promise<bool>(); x.play.started = std::promise<bool>();
    x.cap.opened = std::promise<bool>();  x.cap.started = std::promise<bool>();
    x.stop = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    x.go_play = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    x.go_cap = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (!x.stop || !x.go_play || !x.go_cap) { stop(); error = "Windows could not create the audio thread events."; return false; }

    std::future<bool> po = x.play.opened.get_future(), ps = x.play.started.get_future();
    std::future<bool> co = x.cap.opened.get_future(), cs = x.cap.started.get_future();
    Ctx* cx = &x;
    if (x.play.active) x.play.th = std::thread([cx] { runStream(cx, &cx->play, cx->go_play, true); });
    if (x.cap.active)  x.cap.th  = std::thread([cx] { runStream(cx, &cx->cap, cx->go_cap, !cx->play.active); });

    const bool pok = !x.play.active || po.get();
    const bool cok = !x.cap.active || co.get();
    if (!pok || !cok) {
        error = !pok ? x.play.error : x.cap.error;
        stop();
        return false;
    }
    // Playback first, its first buffer prefilled; then capture.
    bool started_ok = true;
    if (x.play.active) {
        SetEvent(x.go_play);
        started_ok = ps.get();
    }
    if (started_ok && x.cap.active) {
        SetEvent(x.go_cap);
        started_ok = cs.get();
    }
    if (!started_ok) {
        error = (x.play.active && !x.play.error.empty()) ? x.play.error : x.cap.error;
        stop();
        return false;
    }
    impl_->active = true;
    return true;
}

} // namespace wasapi
} // namespace gw

#endif // GW_ENABLE_AUDIO && _WIN32
