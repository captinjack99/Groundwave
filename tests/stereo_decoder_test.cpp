// The receiving end of a stream: mono packets exactly as a one-channel decoder gives them, two-channel
// packets as left and right, a pair with its Side markers, the change between them, and the mixed L, R
// frames on a device.
#include "../include/hw_audio.hpp"
#include "../include/multi_stream.hpp"
#include "../include/stereo_decoder.hpp"
#include "../include/stereo_encoder.hpp"

#include <opus/opus.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace gw;

namespace {
int g_failed = 0;
void check(bool ok, const std::string& what) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what.c_str());
    if (!ok) ++g_failed;
}

OpusConfig config(uint8_t channels, uint32_t bps) {
    OpusConfig c;
    c.sample_rate = 48000;
    c.channels = channels;
    c.bitrate = bps;
    c.frame_ms = 20.f;
    c.vbr = false;
    return c;
}

// 20 ms packets of a tone per channel (right_hz unused for one channel), from packet `first` on.
std::vector<std::vector<uint8_t>> packets(uint8_t channels, int first, int count,
                                          double left_hz, double right_hz) {
    OpusAudioEncoder enc(config(channels, channels == 2 ? 64000u : 32000u));
    std::vector<std::vector<uint8_t>> out;
    std::vector<float> pcm(960u * channels);
    for (int p = first; p < first + count; ++p) {
        for (size_t i = 0; i < 960; ++i)
            for (size_t c = 0; c < channels; ++c)
                pcm[i * channels + c] = static_cast<float>(
                    0.4 * std::sin(6.283185307179586 * (c ? right_hz : left_hz) *
                                   static_cast<double>(static_cast<size_t>(p) * 960 + i) / 48000.0));
        std::vector<uint8_t> pkt;
        if (enc.encode(pcm.data(), pkt)) out.push_back(std::move(pkt));
    }
    return out;
}

double level(const std::vector<float>& lr, size_t channel, double hz, size_t from, size_t n) {
    double s = 0.0, c = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double w = 6.283185307179586 * hz * static_cast<double>(i) / 48000.0;
        s += lr[2 * (from + i) + channel] * std::sin(w);
        c += lr[2 * (from + i) + channel] * std::cos(w);
    }
    return 2.0 * std::sqrt(s * s + c * c) / static_cast<double>(n);
}

LinkPacket packet(std::vector<uint8_t> data, PacketRole role = PacketRole::Ordinary, uint32_t pair = 0) {
    LinkPacket p;
    p.data = std::move(data);
    p.role = role;
    p.pair_known = role != PacketRole::Ordinary;
    p.pair = pair;
    return p;
}

// One, two, or three packets are lost at a time (about 11 % in all). The older ones of a run are
// concealed, and the newest comes from the in-band copy in the packet after it, or all of them from
// redundancy where the packet has it.
void monoExact(bool lose) {
    const auto pk = packets(1, 0, 200, 700.0, 0.0);
    OpusAudioDecoder ref(config(1, 32000));
    StereoDecoder dec(config(1, 32000));
    std::vector<float> want, got, a, b;
    bool equal_channels = true;
    int run = 0;
    const auto keep = [&](size_t n) { if (n > 0) want.insert(want.end(), a.begin(), a.end()); };
    for (size_t i = 0; i < pk.size(); ++i) {
        if (lose && i % 17 >= 9 && i % 17 <= 9 + (i / 17) % 3) {
            ++run;
            dec.lose(1.0);
            continue;
        }
        const auto& p = pk[i];
        int left = run;
        if (run > 0 && ref.dredAvailable() && ref.decodeFromDRED(p.data(), p.size(), run, a) > 0) {
            keep(a.size());
            left = 0;
        }
        for (int k = 0; k + 1 < left; ++k) keep(ref.decodePLC(a));
        if (left > 0) keep(ref.decodeFromFEC(p.data(), p.size(), a));
        run = 0;
        keep(ref.decode(p.data(), p.size(), a));
        b.clear();
        (void)dec.receive(packet(p), b);
        for (size_t k = 0; k + 1 < b.size(); k += 2) {
            got.push_back(b[k]);
            equal_channels = equal_channels && b[k] == b[k + 1];
        }
    }
    check(want.size() == 200 * 960 && want == got && equal_channels && dec.image().kind == StreamAudio::Mono,
          std::string("a mono stream is bit for bit a one-channel decoder's, L = R") +
              (lose ? ", with losses" : ""));
}

// The Side of a pair as an Opus packet, as a marker, and as a byte that is neither.
void markers() {
    OpusConfig oc = config(1, 32000);
    oc.content = OpusContentType::Voice;
    StereoEncoder enc(oc, 24000, 24000);
    StereoDecoder dec(config(1, 32000));
    std::vector<float> x(2 * 960), lr;
    StereoFrame f;
    size_t n = 0;
    // `count` frames with 700 Hz on the left alone; `marker` below 0 sends the coded Side.
    // Gives the level of L - R over the last 200 ms.
    const auto play = [&](int count, int marker) {
        lr.clear();
        for (int k = 0; k < count; ++k) {
            for (size_t i = 0; i < 960; ++i, ++n)
                x[2 * i] = static_cast<float>(0.4 * std::sin(6.283185307179586 * 700.0 *
                                                             static_cast<double>(n) / 48000.0));
            (void)enc.encode(x.data(), f);
            if (marker >= 0) f.side.assign(1, static_cast<uint8_t>(marker));
            (void)dec.receive(packet(f.side, PacketRole::Side, f.pair), lr);
            (void)dec.receive(packet(f.mid, PacketRole::Mid, f.pair), lr);
        }
        double p = 0.0;
        for (size_t i = lr.size() - 2 * 9600; i < lr.size(); i += 2)
            p += std::pow(static_cast<double>(lr[i]) - lr[i + 1], 2.0);
        return std::sqrt(p / 9600.0);
    };
    const double coded = play(75, -1);
    check(coded > 0.2 && lr.size() == 2 * 75 * 960 && dec.image().kind == StreamAudio::Stereo,
          "a pair with its Sides: left and right differ, and the stream is stereo");
    const double silent = play(75, kCarrierSideSilent);
    check(silent < 1e-6 && lr.size() == 2 * 75 * 960 && dec.image().kind == StreamAudio::Stereo,
          "the marker of a silent Side: L = R, nothing is made up, and the stream is still stereo");
    (void)play(75, -1);
    (void)play(75, kCarrierSideNotSent);
    check(dec.image().kind == StreamAudio::MonoSynthesized && dec.sidesRefused() == 0,
          "the marker of a Side not sent counts as a lost Side and not as a refused one");
    (void)play(10, 7);
    check(dec.sidesRefused() == 10 && lr.size() == 2 * 10 * 960 &&
              dec.image().kind == StreamAudio::MonoSynthesized,
          "any other single byte is refused and counted, and the Mid plays on");
}

void change() {
    StereoDecoder dec(config(1, 32000));
    std::vector<float> all, lr;
    const auto play = [&](const std::vector<std::vector<uint8_t>>& pk) {
        for (const auto& p : pk) {
            lr.clear();
            (void)dec.receive(packet(p), lr);
            all.insert(all.end(), lr.begin(), lr.end());
        }
    };
    play(packets(1, 0, 50, 700.0, 0.0));
    check(dec.image().kind == StreamAudio::Mono, "mono packets: the stream is mono");
    play(packets(2, 50, 100, 1000.0, 1500.0));
    check(dec.image().kind == StreamAudio::Stereo, "two-channel packets: the stream is stereo");
    const size_t at = 100 * 960;   // one second into the stereo part
    check(level(all, 0, 1000.0, at, 9600) > 0.3 && level(all, 1, 1500.0, at, 9600) > 0.3 &&
              level(all, 0, 1500.0, at, 9600) < 0.02 && level(all, 1, 1000.0, at, 9600) < 0.02,
          "left is left and right is right");
    // No hole at the change: every 2.5 ms around it carries sound.
    double least = 1.0;
    for (size_t from = 50 * 960 - 480; from < 50 * 960 + 960; from += 120) {
        double power = 0.0;
        for (size_t i = from; i < from + 120; ++i) power += all[2 * i] * all[2 * i];
        least = std::min(least, std::sqrt(power / 120.0));
    }
    check(least > 0.08, "mono to stereo leaves no gap");
    play(packets(1, 150, 100, 700.0, 0.0));
    const size_t end = all.size() / 2 - 9600;
    check(dec.image().kind == StreamAudio::Mono && level(all, 0, 700.0, end, 9600) > 0.3 &&
              level(all, 1, 700.0, end, 9600) > 0.3,
          "back to mono: the same sound on both sides, and the stream reads mono");
    check(all.size() == 2u * 250u * 960u, "no frame added or lost by the changes");
}

void device() {
    RingBuffer a(64), b(64);
    const float one[4] = {0.5f, -0.25f, 0.9f, 0.1f};
    const float two[4] = {0.25f, 0.25f, 0.f, 0.f};
    a.write(one, 4);
    b.write(two, 4);
    RingBuffer* rings[2] = {&a, &b};
    float lr[6], scratch[6];
    const size_t most = ringsReadMixedFrames(rings, 2, lr, 3, scratch);
    check(most == 2 && lr[0] == 0.75f && lr[1] == 0.0f && lr[2] == 0.9f && lr[3] == 0.1f,
          "rings of L, R frames add channel by channel");
    // The rings are empty now. Read on in blocks of three frames.
    float before[2] = {lr[4], lr[5]};
    float largest = std::max(std::fabs(lr[4] - 0.9f), std::fabs(lr[5] - 0.1f));
    size_t sounding = 1;
    for (int k = 0; k < 100; ++k) {
        float more[6];
        const size_t got = ringsReadMixedFrames(rings, 2, more, 3, scratch);
        for (size_t i = 0; i < 3; ++i) {
            largest = std::max({largest, std::fabs(more[2 * i] - before[0]), std::fabs(more[2 * i + 1] - before[1])});
            before[0] = more[2 * i];
            before[1] = more[2 * i + 1];
            sounding += more[2 * i] != 0.f;
        }
        if (got != 0) largest = 1.f;
    }
    check(largest < 0.005f && sounding >= 235 && sounding <= 240 && before[0] == 0.f && before[1] == 0.f,
          "a ring that runs out falls to silence in 5 ms, without a step");
    float m[3], quad[12];
    lr[4] = lr[5] = 0.f;
    framesToDevice(lr, 3, m, 1);
    framesToDevice(lr, 3, quad, 4);
    check(m[0] == 0.5f * (lr[0] + lr[1]) && m[1] == 0.5f * (lr[2] + lr[3]),
          "one channel gets (L+R)/2");
    check(quad[4] == lr[2] && quad[5] == lr[3] && quad[6] == 0.f && quad[7] == 0.f,
          "more channels get L and R on the first two");
}

// A stream the listener's own table does not enable.
void unlisted() {
    MultiStreamCoordinator streams;
    for (const auto& p : packets(2, 0, 3, 1000.0, 1500.0)) {
        LinkPacket s = packet(p);
        s.stream = 5;
        streams.onPacket(s);
    }
    check(streams.rxAvailable(5) == 3 * 960 && streams.rxImage(5).kind == StreamAudio::Stereo,
          "a stream that is not enabled here is heard, in stereo");
}
// A packet of `ms`, joined from packets of 2.5, 10, or 20 ms.
std::vector<uint8_t> packetOf(float ms, uint8_t channels = 1) {
    OpusConfig c = config(channels, 64000u);
    c.frame_ms = ms < 10.f ? 2.5f : ms < 20.f || ms == 30.f ? 10.f : 20.f;
    OpusAudioEncoder enc(c);
    const size_t n = static_cast<size_t>(48.f * c.frame_ms) * channels;
    const int count = static_cast<int>(ms / c.frame_ms + 0.5f);
    std::vector<std::vector<uint8_t>> parts;
    for (int k = 0; k < count; ++k) {
        std::vector<float> pcm(n);
        for (size_t i = 0; i < n; ++i) pcm[i] = static_cast<float>(0.3 * std::sin(0.09 * static_cast<double>(i)));
        std::vector<uint8_t> p;
        if (enc.encode(pcm.data(), p)) parts.push_back(std::move(p));
    }
    if (parts.size() == 1) return parts[0];
    OpusRepacketizer* rp = opus_repacketizer_create();
    bool ok = rp != nullptr && parts.size() == static_cast<size_t>(count);
    for (const auto& p : parts) ok = ok && opus_repacketizer_cat(rp, p.data(), static_cast<opus_int32>(p.size())) == OPUS_OK;
    std::vector<uint8_t> out(4000);
    const opus_int32 got = ok ? opus_repacketizer_out(rp, out.data(), static_cast<opus_int32>(out.size())) : 0;
    if (rp) opus_repacketizer_destroy(rp);
    out.resize(static_cast<size_t>(std::max<opus_int32>(got, 0)));
    return out;
}

// Every duration a packet can have, before the stream turns to two channels: some of them are no
// setting of an encoder here.
void durations() {
    bool ok = true;
    std::string which;
    for (const float ms : {2.5f, 5.f, 10.f, 20.f, 30.f, 40.f, 60.f, 80.f, 100.f, 120.f}) {
        const std::vector<uint8_t> one = packetOf(ms), two = packetOf(20.f, 2);
        std::vector<float> lr;
        bool fine = !one.empty() && !two.empty();
        try {
            StereoDecoder dec(config(1, 32000));
            (void)dec.receive(packet(packetOf(20.f)), lr);
            (void)dec.receive(packet(one), lr);
            (void)dec.receive(packet(two), lr);
        } catch (const std::exception&) {
            fine = false;
        }
        fine = fine && lr.size() / 2 == 1920 + static_cast<size_t>(48.f * ms);
        if (!fine) which += " " + std::to_string(ms);
        ok = ok && fine;
    }
    check(ok, "a two-channel packet after one of any duration plays" + (which.empty() ? std::string() : ", but not after" + which));
}

// The stream's packets change their duration while it is held back 280 ms: the hold stays the same time,
// and no more is made up than it grows by.
void otherDuration() {
    const auto hold = [](double s) { return static_cast<size_t>(std::ceil(0.28 / s - 1e-9)); };
    for (const auto& [from, to] : {std::pair{60.f, 10.f}, {60.f, 20.f}, {40.f, 20.f}, {20.f, 10.f}, {10.f, 60.f}, {20.f, 60.f}}) {
        const std::vector<uint8_t> a = packetOf(from), b = packetOf(to);
        StereoDecoder dec(config(1, 32000));
        dec.setHold(hold);
        std::vector<float> lr;
        double sent_ms = 0.0;
        for (; sent_ms < 3000.0; sent_ms += static_cast<double>(from)) (void)dec.receive(packet(a), lr);
        const double middle = sent_ms;
        for (; sent_ms < middle + 3000.0; sent_ms += static_cast<double>(to)) (void)dec.receive(packet(b), lr);
        const double late = sent_ms - static_cast<double>(lr.size() / 2) / 48.0;
        const double want = std::max(static_cast<double>(hold(from / 1000.0)) * from, static_cast<double>(hold(to / 1000.0)) * to);
        char m[160];
        std::snprintf(m, sizeof m, "packets of %.0f ms become %.0f ms: %.0f ms are held back after it, for %.0f", static_cast<double>(from),
                      static_cast<double>(to), late, want);
        check(std::abs(late - want) <= 20.0, m);
    }
    // Pairs whose Sides come 100 ms ahead of their Mids: the Sides of the new duration meet the last Mids
    // of the old one.
    for (const auto& [from, to] : {std::pair{60.f, 20.f}, {40.f, 20.f}, {20.f, 40.f}, {20.f, 60.f}}) {
        const std::vector<uint8_t> a = packetOf(from), b = packetOf(to);
        StereoDecoder dec(config(1, 32000));
        dec.setHold(hold);
        std::vector<float> lr;
        struct Part { double at; bool side; uint32_t n; const std::vector<uint8_t>* data; };
        std::vector<Part> parts;
        double sent_ms = 0.0;
        for (uint32_t n = 0; sent_ms < 6000.0; ++n) {
            const bool old = sent_ms < 3000.0;
            parts.push_back({sent_ms - 100.0, true, n, old ? &a : &b});
            parts.push_back({sent_ms, false, n, old ? &a : &b});
            sent_ms += static_cast<double>(old ? from : to);
        }
        std::stable_sort(parts.begin(), parts.end(), [](const Part& x, const Part& y) { return x.at < y.at; });
        for (const Part& p : parts) (void)dec.receive(packet(*p.data, p.side ? PacketRole::Side : PacketRole::Mid, p.n), lr);
        const double late = sent_ms - static_cast<double>(lr.size() / 2) / 48.0;
        const double want = std::max(static_cast<double>(hold(from / 1000.0)) * from, static_cast<double>(hold(to / 1000.0)) * to);
        char m[160];
        std::snprintf(m, sizeof m, "pairs of %.0f ms become %.0f ms: %.0f ms are held back after it, for %.0f", static_cast<double>(from),
                      static_cast<double>(to), late, want);
        check(std::abs(late - want) <= 20.0, m);
    }
    // Packets of the shortest and the longest duration by turns.
    const std::vector<uint8_t> a = packetOf(2.5f), b = packetOf(120.f);
    StereoDecoder dec(config(1, 32000));
    dec.setHold(hold);
    std::vector<float> lr;
    size_t most = 0;
    for (int k = 0; k < 200; ++k) most = std::max(most, dec.receive(packet(k % 2 ? b : a), lr));
    const double made = static_cast<double>(lr.size() / 2) / 48.0;
    char m[160];
    std::snprintf(m, sizeof m, "200 packets of 2.5 and 120 ms by turns, 12250 ms, play %.0f ms, %.0f at most with one", made,
                  static_cast<double>(most) / 48.0);
    check(made <= 2.0 * 12250.0 && static_cast<double>(most) / 48.0 <= 600.0, m);
}

// A player with a reserve of its own: a hold that starts adds nothing, and conceal() goes on from the last
// sample without a step.
void playerConceals() {
    const auto pk = packets(1, 0, 60, 700.0, 0.0);
    StereoDecoder dec(config(1, 32000));
    std::vector<float> lr;
    check(dec.conceal(20.0, lr) == 0 && lr.empty(), "nothing is concealed before the first packet");
    for (size_t i = 0; i < 20; ++i) (void)dec.receive(packet(pk[i]), lr);
    dec.setHold([](double) { return size_t{14}; }, false);
    size_t held = 0;
    for (size_t i = 20; i < 34; ++i) held += dec.receive(packet(pk[i]), lr);
    check(held == 0 && lr.size() / 2 == 20 * 960, "a hold that starts gives nothing until it is full");
    const size_t from = lr.size() / 2;
    check(dec.conceal(40.0, lr) == 1920, "40 ms are concealed on request");
    for (size_t i = 34; i < 60; ++i) (void)dec.receive(packet(pk[i]), lr);
    double step = 0.0, usual = 0.0;
    for (size_t i = 9600; i < lr.size() / 2; ++i) {
        double& most = i + 1 >= from && i < from + 1920 + 960 ? step : usual;
        most = std::max(most, std::abs(static_cast<double>(lr[2 * i]) - lr[2 * i - 2]));
    }
    check(step < 1.5 * usual, "without a step where it begins and ends");
}

} // namespace

int main() {
    monoExact(false);
    monoExact(true);
    markers();
    change();
    durations();
    otherDuration();
    playerConceals();
    device();
    unlisted();
    std::printf("%s\n", g_failed ? "FAILED" : "all passed");
    return g_failed ? 1 : 0;
}
