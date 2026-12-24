// The receiving end of a stream: mono packets exactly as a one-channel decoder gives them, two-channel
// packets as left and right, a pair with its Side markers, the change between them, and the mixed L, R
// frames on a device.
#include "../include/hw_audio.hpp"
#include "../include/multi_stream.hpp"
#include "../include/stereo_decoder.hpp"
#include "../include/stereo_encoder.hpp"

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
} // namespace

int main() {
    monoExact(false);
    monoExact(true);
    markers();
    change();
    device();
    unlisted();
    std::printf("%s\n", g_failed ? "FAILED" : "all passed");
    return g_failed ? 1 : 0;
}
