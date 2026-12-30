// Exclusive-mode device layer on a real device: the VB-Audio virtual cable.
//
// Sound rule: a stream is opened ONLY on the cable, selected by exact name
// (playback "CABLE Input (VB-Audio Virtual Cable)", capture "CABLE Output
// (VB-Audio Virtual Cable)") and by backend id, and carries silence or a
// pattern that only the cable carries. No other device and no default device
// is ever opened. When either cable end is missing the test prints why and
// returns 77 (registered as Skipped) before anything is opened. On other
// platforms, and with the audio layer disabled, it compiles to that skip.
//
// What the cable can and cannot prove: it is NOT bit transparent. It
// quantizes samples to multiples of 64 codes (24-bit scale) at 96 kHz and
// averages pairs of frames at 192 kHz. So the pattern gate here checks that
// the pattern comes back aligned within that quantization, with the latency
// measured in periods, with exact frame counts and no discontinuity. Bit
// exactness of the exclusive path needs a hardware loop (a device whose
// output is wired to its input digitally) and is not gated here.
//
// Also covered: the engine's default start() path (mono rings), a stop and
// restart of one object under load, and the open that fails against a held
// pair (the refusal is named as a refusal, and the holder keeps running).
// Still not provable on the cable: the shared fallback after a refusal (Windows
// blocks a shared open while another program holds the endpoint exclusively,
// and the exclusive-control setting of the cable is not changed from a test),
// recovery from a lost or removed device (the cable cannot be removed), and a
// stuck driver call.
//
// Not gated on purpose: playbackUnderrunFrames() (it counts the silence the
// layer plays when the ring is empty), and the played-against-captured frame
// difference in shared mode (it exceeds 4 periods there; it is printed). The
// 4-period limit holds in exclusive mode only.
#include <cstdio>

#if defined(_WIN32) && defined(GW_ENABLE_AUDIO)

#include "hw_audio.hpp"
#include "soundcard_modem.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

using namespace gw;

namespace {

const char* const kPb  = "CABLE Input (VB-Audio Virtual Cable)";
const char* const kCap = "CABLE Output (VB-Audio Virtual Cable)";

int g_fail = 0;
void check(bool ok, const std::string& what) {
    std::printf("  %s: %s\n", ok ? "PASS" : "FAIL", what.c_str());
    if (!ok) ++g_fail;
}

const char* fmtName(DeviceSampleFormat f) {
    switch (f) {
        case DeviceSampleFormat::S16: return "s16";
        case DeviceSampleFormat::S24: return "s24";
        case DeviceSampleFormat::S24in32: return "s24in32";
        case DeviceSampleFormat::S32: return "s32";
        case DeviceSampleFormat::F32: return "f32";
        default: return "none";
    }
}
const char* modeName(DeviceStreamMode m) {
    return m == DeviceStreamMode::Exclusive ? "exclusive" : "shared";
}

/// Select the cable pair by exact name and backend id. False when either end is missing.
bool selectCable(const HWAudioDevice& dev, HWAudioConfig& cfg) {
    bool pb = false, cap = false;
    for (const AudioDeviceInfo& d : dev.playbackDevices())
        if (d.name == kPb) {
            cfg.playback_device = static_cast<int>(d.id);
            cfg.playback_name = d.name;
            cfg.playback_raw_id = d.raw_id;
            pb = true;
        }
    for (const AudioDeviceInfo& d : dev.captureDevices())
        if (d.name == kCap) {
            cfg.capture_device = static_cast<int>(d.id);
            cfg.capture_name = d.name;
            cfg.capture_raw_id = d.raw_id;
            cap = true;
        }
    return pb && cap;
}

HWAudioConfig cableConfig(const HWAudioDevice& dev, uint32_t rate, DeviceStreamPolicy pol) {
    HWAudioConfig cfg;
    selectCable(dev, cfg);
    cfg.sample_rate = rate;
    cfg.buffer_frames = 512;
    cfg.capture_channels = 2;
    cfg.playback_channels = 2;
    cfg.stream_policy = pol;
    return cfg;
}

void printRates(const HWAudioDevice& d) {
    const HWAudioRates r = d.actualRates();
    std::printf("  requested %u playback %u (%s, %s, announced %u) capture %u (%s, %s, announced %u) channels pb %u cap %u\n",
                r.requested, r.playback, modeName(r.playback_mode), fmtName(r.playback_format), r.playback_announced,
                r.capture, modeName(r.capture_mode), fmtName(r.capture_format), r.capture_announced,
                d.actualPlaybackChannels(), d.actualCaptureChannels());
    std::printf("  streamNotice: [%s]\n", d.streamNotice().c_str());
}

long long absll(long long v) { return v < 0 ? -v : v; }

/// Move everything the capture ring holds into `out`, for `seconds`.
void collect(RingBuffer& rx, double seconds, std::vector<float>& out) {
    std::vector<float> tmp(1 << 15);
    const auto t0 = std::chrono::steady_clock::now();
    auto pull = [&]() {
        size_t n;
        while ((n = rx.read(tmp.data(), tmp.size())) > 0) out.insert(out.end(), tmp.begin(), tmp.begin() + n);
    };
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < seconds) {
        pull();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    pull();
}

// ---------------------------------------------------------------------------
// Pattern: blocks of kBlock frames, each block a constant per channel taken
// from a seeded 32-bit LCG over the full 24-bit range (different per channel).
// Constant blocks survive the cable's frame-pair averaging at 192 kHz except
// on the two frames at each edge, which the comparison skips.
// ---------------------------------------------------------------------------
constexpr size_t kBlock = 32;
constexpr double kQuantCodes = 64.0;   // the cable's step at 96 kHz, in 24-bit codes
constexpr double kScale = 8388608.0;   // 2^23

struct Pattern {
    std::vector<float> pcm;   // interleaved, 2 channels, the whole transmission
    size_t lead = 0;          // silent frames before the pattern
    size_t body = 0;          // pattern frames
};

Pattern makePattern(uint32_t rate) {
    Pattern p;
    p.lead = static_cast<size_t>(rate / 5);                       // 0.2 s
    p.body = (static_cast<size_t>(rate) * 2 / kBlock) * kBlock;   // 2 s, whole blocks
    const size_t tail = p.lead;
    p.pcm.assign((p.lead + p.body + tail) * 2, 0.f);
    uint32_t s0 = 0x1234567u, s1 = 0x9abcdefu;
    auto next = [](uint32_t& s) {
        s = s * 1664525u + 1013904223u;
        return static_cast<int>((s >> 8) & 0xFFFFFFu) - 8388608;   // -2^23 .. 2^23-1
    };
    for (size_t b = 0; b < p.body / kBlock; ++b) {
        const float v0 = static_cast<float>(next(s0)) / static_cast<float>(kScale);
        const float v1 = static_cast<float>(next(s1)) / static_cast<float>(kScale);
        for (size_t k = 0; k < kBlock; ++k) {
            const size_t f = p.lead + b * kBlock + k;
            p.pcm[2 * f] = v0;
            p.pcm[2 * f + 1] = v1;
        }
    }
    return p;
}

bool interiorFrame(size_t k) { const size_t m = k % kBlock; return m >= 2 && m < kBlock - 2; }

struct Alignment { bool found = false; size_t latency = 0; };

/// Latency L (frames) such that capture frame n + L carries pattern frame n,
/// found on the interior frames of the first 24 blocks of the body.
Alignment align(const Pattern& p, const std::vector<float>& cap) {
    Alignment a;
    const size_t cf = cap.size() / 2;
    const double tol = kQuantCodes / kScale;
    for (size_t L = 0; L + p.lead + p.body <= cf; ++L) {
        bool all = true;
        // Every interior frame of the first 24 blocks: a block-center key alone
        // would match at any of 28 shifts, because a block is constant.
        for (size_t k = 0; k < 24 * kBlock && all; ++k) {
            if (!interiorFrame(k)) continue;
            const size_t n = p.lead + k;
            for (int ch = 0; ch < 2; ++ch)
                if (std::fabs(static_cast<double>(cap[2 * (n + L) + ch]) - p.pcm[2 * n + ch]) > tol) { all = false; break; }
        }
        if (all) { a.found = true; a.latency = L; return a; }
    }
    return a;
}

struct PatternResult { size_t compared = 0, bad = 0; double max_err_codes = 0; };

PatternResult comparePattern(const Pattern& p, const std::vector<float>& cap, size_t L) {
    PatternResult r;
    const double tol = kQuantCodes / kScale;
    for (size_t k = 0; k < p.body; ++k) {
        if (!interiorFrame(k)) continue;
        const size_t n = p.lead + k;
        for (int ch = 0; ch < 2; ++ch) {
            const double e = std::fabs(static_cast<double>(cap[2 * (n + L) + ch]) - p.pcm[2 * n + ch]);
            ++r.compared;
            if (e > tol) {
                if (r.bad == 0) std::printf("  first mismatch: body frame %zu channel %d sent %.6f got %.6f\n", k, ch,
                                            p.pcm[2 * n + ch], cap[2 * (n + L) + ch]);
                ++r.bad;
            }
            if (e * kScale > r.max_err_codes) r.max_err_codes = e * kScale;
        }
    }
    return r;
}

// ---------------------------------------------------------------------------
// Cases
// ---------------------------------------------------------------------------

void caseEnumeration(HWAudioDevice& dev) {
    std::printf("\n[enumeration, no stream]\n");
    HWAudioConfig cfg = cableConfig(dev, 192000, DeviceStreamPolicy::ExclusiveOnly);
    DeviceCaps caps;
    check(dev.queryCaps(cfg, caps), "queryCaps on the cable pair returns");
    const DeviceDirectionCaps* ds[2] = {&caps.playback, &caps.capture};
    for (int i = 0; i < 2; ++i) {
        const DeviceDirectionCaps& d = *ds[i];
        const std::string who = i ? "capture" : "playback";
        std::printf("  %s: queried %d exclusive_capable %d mix %u/%u device channels %u, %zu entries\n", who.c_str(),
                    d.queried ? 1 : 0, d.exclusive_capable ? 1 : 0, d.mix_rate, d.mix_channels, d.device_channels,
                    d.exclusive.size());
        check(d.queried && d.exclusive_capable, who + " queried and exclusive capable");
        check(d.mix_rate == 192000, who + " mix rate 192000");
        const uint32_t need = formatBit(DeviceSampleFormat::S16) | formatBit(DeviceSampleFormat::S24);
        const uint32_t not_wanted = formatBit(DeviceSampleFormat::S24in32) | formatBit(DeviceSampleFormat::S32) |
                                    formatBit(DeviceSampleFormat::F32);
        for (uint32_t r : {48000u, 96000u, 192000u}) {
            uint32_t f = 0;
            for (const DeviceRateCaps& e : d.exclusive)
                if (e.rate == r && e.channels == 2) f |= e.formats;
            std::printf("    %u Hz 2 ch formats 0x%x\n", r, f);
            check((f & need) == need && (f & not_wanted) == 0,
                  who + " " + std::to_string(r) + " Hz at 2 ch takes s16 and s24 only");
        }
        const std::vector<uint32_t> r1 = exclusiveRatesFor(d, 1), r2 = exclusiveRatesFor(d, 2);
        for (uint32_t r : {48000u, 96000u, 192000u}) {
            bool a = false, b = false;
            for (uint32_t x : r1) a = a || x == r;
            for (uint32_t x : r2) b = b || x == r;
            check(a && b, who + " lists " + std::to_string(r) + " Hz at 1 and 2 channels");
        }
    }
    for (uint16_t ch : {uint16_t(0), uint16_t(1), uint16_t(2)}) {
        HWAudioConfig s = cfg;
        s.playback_channels = ch;
        s.capture_channels = ch;
        const DeviceRateChoice rc = dev.resolveDeviceRate(s);
        std::printf("  resolveDeviceRate at %u channels: %u Hz, notice [%s]\n", ch, rc.rate, rc.shared_notice.c_str());
        check(rc.rate == 192000 && rc.policy == DeviceStreamPolicy::ExclusiveThenShared && rc.shared_notice.empty(),
              "resolveDeviceRate on the cable pair at " + std::to_string(ch) + " channels is 192000, exclusive");
    }
    const std::vector<uint32_t> sup = dev.supportedSampleRates(cfg);
    for (uint32_t r : {48000u, 96000u, 192000u}) {
        bool in = false;
        for (uint32_t x : sup) in = in || x == r;
        check(in, "supportedSampleRates holds " + std::to_string(r));
    }

    // Printed, not gated: every endpoint by name (a query opens no stream).
    std::printf("  every endpoint (printed, not gated):\n");
    for (int dir = 0; dir < 2; ++dir) {
        const auto& list = dir ? dev.captureDevices() : dev.playbackDevices();
        for (const AudioDeviceInfo& d : list) {
            HWAudioConfig s;
            s.playback_channels = 2;
            s.capture_channels = 2;
            if (dir) { s.capture_device = static_cast<int>(d.id); s.capture_name = d.name; s.capture_raw_id = d.raw_id; }
            else     { s.playback_device = static_cast<int>(d.id); s.playback_name = d.name; s.playback_raw_id = d.raw_id; }
            DeviceCaps c;
            dev.queryCaps(s, c);
            const DeviceDirectionCaps& dc = dir ? c.capture : c.playback;
            std::printf("    %s [%s] mix %u/%u exclusive@2ch:", dir ? "capture " : "playback", d.name.c_str(),
                        dc.mix_rate, dc.mix_channels);
            for (uint32_t r : exclusiveRatesFor(dc, 2)) std::printf(" %u", r);
            std::printf("\n");
        }
    }
}

void caseExclusiveLoop(uint32_t rate) {
    std::printf("\n[exclusive loop at %u Hz, 2 channels, 3 s]\n", rate);
    HWAudioDevice dev;
    if (!dev.init()) { check(false, "init"); return; }
    HWAudioConfig cfg = cableConfig(dev, rate, DeviceStreamPolicy::ExclusiveOnly);

    const Pattern pat = makePattern(rate);
    RingBuffer tx(1u << 21), rx(1u << 21);
    check(tx.write(pat.pcm.data(), pat.pcm.size()) == pat.pcm.size(), "the whole pattern fits the TX ring");

    const bool ok = dev.startDuplexChannels(tx, rx, cfg);
    std::printf("  start %d [%s]\n", ok ? 1 : 0, dev.lastError().c_str());
    check(ok, "startDuplexChannels exclusive");
    if (!ok) return;
    printRates(dev);
    const HWAudioRates r = dev.actualRates();
    check(r.playback == rate && r.capture == rate, "both directions run at the requested rate");
    check(r.playback_mode == DeviceStreamMode::Exclusive && r.capture_mode == DeviceStreamMode::Exclusive,
          "both directions exclusive");
    check(r.playback_format == DeviceSampleFormat::S24 && r.capture_format == DeviceSampleFormat::S24,
          "the driver took s24 both ways");
    check(dev.streamNotice().empty(), "no stream notice");

    std::vector<float> cap;
    collect(rx, 3.0, cap);
    const bool running = dev.isRunning();
    const uint64_t lost = dev.rerouteCount();
    dev.stop();
    collect(rx, 0.0, cap);   // whatever the stop left in the ring

    const long long pb = static_cast<long long>(dev.playbackFramesMoved());
    const long long cp = static_cast<long long>(dev.captureFramesMoved());
    const long long period = static_cast<long long>(rate / 100);   // 10 ms
    std::printf("  playback frames %lld, capture frames %lld, difference %lld, limit 4 periods = %lld, overrun events %llu, clipped %llu, reroutes %llu\n",
                pb, cp, pb - cp, 4 * period, static_cast<unsigned long long>(dev.captureOverrunEvents()),
                static_cast<unsigned long long>(dev.playbackClippedSamples()), static_cast<unsigned long long>(lost));
    check(running, "still running after 3 s (no device loss)");
    check(dev.captureOverrunEvents() == 0, "no capture overrun events");
    check(dev.playbackClippedSamples() == 0, "no clipped samples");
    check(absll(pb - cp) <= 4 * period, "frames moved differ by at most 4 periods");
    check(static_cast<long long>(cap.size() / 2) == cp, "frames read from the capture ring equal the frames the layer took");
    check(tx.available() == 0, "the whole pattern was played");

    const Alignment a = align(pat, cap);
    check(a.found, "the pattern returns aligned within the cable's quantization");
    if (!a.found) return;
    const PatternResult pr = comparePattern(pat, cap, a.latency);
    std::printf("  latency %zu frames = %.2f periods (%.1f ms); compared %zu samples, %zu outside 64 codes, max error %.1f codes\n",
                a.latency, static_cast<double>(a.latency) / static_cast<double>(period),
                1000.0 * static_cast<double>(a.latency) / rate, pr.compared, pr.bad, pr.max_err_codes);
    check(pr.compared > 0 && pr.bad == 0, "every pattern sample is within 64 codes of what was sent (no discontinuity)");
    check(a.latency < static_cast<size_t>(40 * period), "latency under 40 periods");
}

void caseShared(uint32_t rate) {
    std::printf("\n[shared fallback (SharedOnly) requested at %u Hz, 1.5 s]\n", rate);
    HWAudioDevice dev;
    if (!dev.init()) { check(false, "init"); return; }
    HWAudioConfig cfg = cableConfig(dev, rate, DeviceStreamPolicy::SharedOnly);
    std::vector<float> silence(2 * 4800, 0.f);
    RingBuffer tx(1u << 20), rx(1u << 20);
    tx.write(silence.data(), silence.size());
    const bool ok = dev.startDuplexChannels(tx, rx, cfg);
    std::printf("  start %d [%s]\n", ok ? 1 : 0, dev.lastError().c_str());
    check(ok, "SharedOnly opens");
    if (!ok) return;
    printRates(dev);
    const HWAudioRates r = dev.actualRates();
    check(r.playback_mode == DeviceStreamMode::Shared && r.capture_mode == DeviceStreamMode::Shared, "both directions shared");
    check(dev.streamNotice().find("not passed bit for bit") != std::string::npos, "the notice says not passed bit for bit");
    if (rate != 192000) {
        check(r.playback == 192000 && r.capture == 192000 && r.playback_announced == 192000 && r.capture_announced == 192000,
              "device runs at the mix rate and announces it");
        check(dev.streamNotice().find(std::to_string(rate)) != std::string::npos &&
              dev.streamNotice().find("192000") != std::string::npos, "the notice names both rates");
    }
    std::vector<float> sink;
    collect(rx, 1.5, sink);
    const bool running = dev.isRunning();
    dev.stop();
    const long long pb = static_cast<long long>(dev.playbackFramesMoved());
    const long long cp = static_cast<long long>(dev.captureFramesMoved());
    std::printf("  playback frames %lld, capture frames %lld, difference %lld (shared mode: printed, not gated)\n", pb, cp, pb - cp);
    check(running, "still running");
    check(dev.captureOverrunEvents() == 0, "no capture overrun events");
}

void caseRefusal() {
    std::printf("\n[refusal: a second open on the held pair]\n");
    HWAudioDevice a;
    if (!a.init()) { check(false, "init"); return; }
    HWAudioConfig cfg = cableConfig(a, 192000, DeviceStreamPolicy::ExclusiveOnly);
    std::vector<float> silence(2 * 4800, 0.f);
    RingBuffer tx(1u << 20), rx(1u << 20);
    tx.write(silence.data(), silence.size());
    const bool oka = a.startDuplexChannels(tx, rx, cfg);
    check(oka, "A opens the pair exclusive");
    if (!oka) return;

    HWAudioDevice b;
    if (!b.init()) { check(false, "init B"); a.stop(); return; }
    RingBuffer tx2(1u << 16), rx2(1u << 16);
    HWAudioConfig cb = cfg;
    cb.stream_policy = DeviceStreamPolicy::ExclusiveThenShared;
    const bool b1 = b.startDuplexChannels(tx2, rx2, cb);
    std::printf("  B ExclusiveThenShared: %d [%s]\n", b1 ? 1 : 0, b.lastError().c_str());
    // A held pair is not a rate problem: the refusal is classified as such and
    // the shared fallback is tried. Windows also blocks a shared open while an
    // exclusive holder exists, so the fallback itself cannot succeed on the
    // cable; what is checked is that the sentence is the refusal's, not "does
    // not accept this rate". The capture end is opened first (the open order is
    // capture, then playback), so it is the one named.
    check(!b1, "B (ExclusiveThenShared) is refused");
    check((b.lastError().find(kCap) != std::string::npos || b.lastError().find(kPb) != std::string::npos) &&
          b.lastError().find("another program holds it in exclusive mode") != std::string::npos &&
          b.lastError().find("does not accept") == std::string::npos,
          "the sentence names a cable device and says another program holds it in exclusive mode");
    cb.stream_policy = DeviceStreamPolicy::ExclusiveOnly;
    const bool b2 = b.startDuplexChannels(tx2, rx2, cb);
    std::printf("  B ExclusiveOnly: %d [%s]\n", b2 ? 1 : 0, b.lastError().c_str());
    check(!b2, "B (ExclusiveOnly) is refused");
    check(b.lastError().find("choose Automatic") != std::string::npos ||
          b.lastError().find("Choose Automatic") != std::string::npos, "the sentence ends with the Automatic advice");
    check(b.lastError().find("does not accept") == std::string::npos, "the refusal is not reported as an unsupported rate");

    // A is exclusive, so B's refused opens cannot have cut it off; A keeps moving frames.
    const uint64_t a_pb0 = a.playbackFramesMoved(), a_cp0 = a.captureFramesMoved();
    std::vector<float> sink;
    collect(rx, 0.5, sink);
    check(a.isRunning(), "A still runs");
    check(a.playbackFramesMoved() > a_pb0 && a.captureFramesMoved() > a_cp0, "A still moves frames both ways after B's refusals");
    a.stop();
}

/// A shared stream A on the pair, then an exclusive open B at the same pair.
/// Windows cuts A off at B's Initialize whether or not B then goes on to fail,
/// so this is printed, not gated: which of A's directions survived and what B
/// reported. B opens capture first and refuses everything it can know before
/// Initialize, so a request that cannot open (an unsupported rate) never gets
/// as far as cutting A off; that part is gated.
void caseEviction() {
    std::printf("\n[a shared stream, then an exclusive open on the same pair]\n");
    HWAudioDevice a;
    if (!a.init()) { check(false, "init"); return; }
    HWAudioConfig cfg = cableConfig(a, 192000, DeviceStreamPolicy::SharedOnly);
    std::vector<float> silence(2 * 4800, 0.f);
    RingBuffer tx(1u << 20), rx(1u << 20);
    tx.write(silence.data(), silence.size());
    const bool oka = a.startDuplexChannels(tx, rx, cfg);
    check(oka, "A opens the pair shared");
    if (!oka) return;
    std::vector<float> sink;
    collect(rx, 0.3, sink);

    HWAudioDevice b;
    if (!b.init()) { check(false, "init B"); a.stop(); return; }
    RingBuffer tx2(1u << 16), rx2(1u << 16);
    HWAudioConfig cb = cableConfig(b, 384000, DeviceStreamPolicy::ExclusiveOnly);   // the cable does not take it
    const uint64_t pb0 = a.playbackFramesMoved(), cp0 = a.captureFramesMoved();
    const bool b1 = b.startDuplexChannels(tx2, rx2, cb);
    collect(rx, 0.5, sink);
    check(!b1, "B at an unsupported rate is refused");
    check(a.isRunning() && a.playbackFramesMoved() > pb0 && a.captureFramesMoved() > cp0,
          "the refused open did not cut A off in either direction");

    cb = cableConfig(b, 192000, DeviceStreamPolicy::ExclusiveOnly);
    const uint64_t pb1 = a.playbackFramesMoved(), cp1 = a.captureFramesMoved();
    const bool b2 = b.startDuplexChannels(tx2, rx2, cb);
    std::printf("  B exclusive at 192000 Hz: %d [%s]\n", b2 ? 1 : 0, b.lastError().c_str());
    collect(rx, 0.5, sink);
    std::printf("  A after B: running %d, playback frames +%llu, capture frames +%llu (printed, not gated)\n",
                a.isRunning() ? 1 : 0, static_cast<unsigned long long>(a.playbackFramesMoved() - pb1),
                static_cast<unsigned long long>(a.captureFramesMoved() - cp1));
    if (b2) b.stop();
    a.stop();
}

/// The engine's default path: start() with mono rings, the device picks the
/// channel count. Cable only, silence on the transmit side.
void caseMonoStart(uint32_t rate) {
    std::printf("\n[start() (mono rings, device picks the channels) at %u Hz, exclusive, 1.5 s]\n", rate);
    HWAudioDevice dev;
    if (!dev.init()) { check(false, "init"); return; }
    HWAudioConfig cfg = cableConfig(dev, rate, DeviceStreamPolicy::ExclusiveOnly);
    cfg.playback_channels = 0;
    cfg.capture_channels = 0;
    RingBuffer tx(1u << 20), rx(1u << 20);
    std::vector<float> silence(4800, 0.f);
    tx.write(silence.data(), silence.size());
    const bool ok = dev.start(tx, rx, cfg);
    std::printf("  start %d [%s]\n", ok ? 1 : 0, dev.lastError().c_str());
    check(ok, "start() opens the cable exclusive");
    if (!ok) return;
    printRates(dev);
    const HWAudioRates r = dev.actualRates();
    check(r.playback == rate && r.capture == rate, "both directions run at the requested rate");
    check(r.playback_mode == DeviceStreamMode::Exclusive && r.capture_mode == DeviceStreamMode::Exclusive,
          "both directions exclusive");
    check(dev.actualPlaybackChannels() >= 1 && dev.actualCaptureChannels() >= 1, "the device picked a channel count both ways");
    std::vector<float> got;
    collect(rx, 1.5, got);
    const bool running = dev.isRunning();
    dev.stop();
    collect(rx, 0.0, got);   // whatever the stop left in the ring
    std::printf("  playback frames %llu, capture frames %llu, mono samples read %zu\n",
                static_cast<unsigned long long>(dev.playbackFramesMoved()),
                static_cast<unsigned long long>(dev.captureFramesMoved()), got.size());
    check(running, "still running");
    check(dev.captureOverrunEvents() == 0, "no capture overrun events");
    check(got.size() > rate / 2, "the mono capture ring received about the captured frames (one sample per frame)");
    check(static_cast<long long>(got.size()) == static_cast<long long>(dev.captureFramesMoved()),
          "one mono sample per captured frame");
}

/// stop() and start() again on one object, three times, with the transmit ring
/// kept full and the receive ring drained the whole time. Printed: the
/// restart time. What this cannot show: a restart after a device was lost or
/// removed (the cable cannot be removed from here).
void caseRestartUnderLoad(uint32_t rate) {
    std::printf("\n[stop and restart under load at %u Hz, exclusive, 3 rounds]\n", rate);
    HWAudioDevice dev;
    if (!dev.init()) { check(false, "init"); return; }
    HWAudioConfig cfg = cableConfig(dev, rate, DeviceStreamPolicy::ExclusiveOnly);
    RingBuffer tx(1u << 20), rx(1u << 20);
    std::vector<float> chunk(2 * 2400, 0.f);   // 2400 frames of silence per pass
    for (int round = 0; round < 3; ++round) {
        const auto t0 = std::chrono::steady_clock::now();
        const bool ok = dev.startDuplexChannels(tx, rx, cfg);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        std::printf("  round %d: start %d in %.1f ms [%s]\n", round, ok ? 1 : 0, ms, dev.lastError().c_str());
        check(ok, "round " + std::to_string(round) + " opens");
        if (!ok) return;
        std::vector<float> sink;
        const auto t1 = std::chrono::steady_clock::now();
        while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count() < 0.6) {
            while (tx.available() < chunk.size() * 8) tx.write(chunk.data(), chunk.size());
            collect(rx, 0.02, sink);
        }
        check(dev.isRunning(), "round " + std::to_string(round) + " runs under load");
        check(dev.playbackFramesMoved() > rate / 4 && dev.captureFramesMoved() > rate / 4,
              "round " + std::to_string(round) + " moved frames both ways");
        check(dev.captureOverrunEvents() == 0, "round " + std::to_string(round) + " has no capture overrun events");
        const auto t2 = std::chrono::steady_clock::now();
        dev.stop();
        std::printf("  round %d: stop in %.1f ms\n", round,
                    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t2).count());
        // Leave nothing queued for the next round.
        std::vector<float> drop(1 << 15);
        while (tx.read(drop.data(), drop.size()) > 0) {}
        while (rx.read(drop.data(), drop.size()) > 0) {}
    }
}

void caseUnsupportedRate() {
    std::printf("\n[an unsupported rate]\n");
    HWAudioDevice dev;
    if (!dev.init()) { check(false, "init"); return; }
    HWAudioConfig cfg = cableConfig(dev, 384000, DeviceStreamPolicy::ExclusiveOnly);
    std::vector<float> silence(2 * 4800, 0.f);
    RingBuffer tx(1u << 16), rx(1u << 16);
    tx.write(silence.data(), silence.size());
    const bool ok = dev.startDuplexChannels(tx, rx, cfg);
    std::printf("  start %d [%s] lastRequestedRate %u\n", ok ? 1 : 0, dev.lastError().c_str(), dev.lastRequestedRate());
    check(!ok, "384000 Hz is refused");
    check(dev.lastError().find("384000") != std::string::npos, "the sentence names 384000");
    check(dev.lastRequestedRate() == 384000, "lastRequestedRate is 384000");
    if (ok) dev.stop();
}

}  // namespace

int main() {
    std::printf("wasapi_cable_test: exclusive-mode device layer on the VB-Audio cable only\n");
    {
        HWAudioDevice probe;
        if (!probe.init()) {
            std::printf("SKIP: the audio layer did not initialize; nothing opened\n");
            return 77;
        }
        HWAudioConfig cfg;
        if (!selectCable(probe, cfg)) {
            std::printf("SKIP: '%s' and '%s' are not both present; nothing opened\n", kPb, kCap);
            return 77;
        }
        caseEnumeration(probe);
    }
    caseExclusiveLoop(192000);
    caseExclusiveLoop(96000);
    caseShared(192000);
    caseShared(96000);
    caseMonoStart(192000);
    caseMonoStart(96000);
    caseRestartUnderLoad(96000);
    caseRefusal();
    caseEviction();
    caseUnsupportedRate();
    std::printf("\nwasapi_cable_test: %s (%d failed checks)\n", g_fail ? "FAILED" : "passed", g_fail);
    return g_fail ? 1 : 0;
}

#else

int main() {
    std::printf("SKIP: the cable test runs on Windows with the audio layer enabled; nothing opened\n");
    return 77;
}

#endif
