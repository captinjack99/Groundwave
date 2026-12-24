// The receiving end of a stream: mono packets exactly as a one-channel decoder gives them, two-channel
// packets as left and right, the change between the two, and the mixed L, R frames on a device.
#include "../include/frame.hpp"
#include "../include/hw_audio.hpp"
#include "../include/multi_stream.hpp"
#include "../include/stereo_decoder.hpp"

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

// Every 17th packet or so is lost (about 6 %), recovered as the receiver does it.
void monoExact(bool lose) {
    const auto pk = packets(1, 0, 200, 700.0, 0.0);
    OpusAudioDecoder ref(config(1, 32000));
    StereoDecoder dec(config(1, 32000));
    std::vector<float> want, got, a, b;
    bool equal_channels = true, lost = false;
    const auto take = [&]() {
        want.insert(want.end(), a.begin(), a.end());
        for (size_t i = 0; i + 1 < b.size(); i += 2) {
            got.push_back(b[i]);
            equal_channels = equal_channels && b[i] == b[i + 1];
        }
    };
    for (size_t i = 0; i < pk.size(); ++i) {
        if (lose && i % 17 == 9) { lost = true; continue; }
        const auto& p = pk[i];
        if (lost) {
            if (i % 2) { (void)ref.decodePLC(a); (void)dec.decodePLC(b); }
            else {
                (void)ref.decodeFromFEC(p.data(), p.size(), a);
                (void)dec.decodeFromFEC(p.data(), p.size(), b);
            }
            take();
            lost = false;
        }
        (void)ref.decode(p.data(), p.size(), a);
        (void)dec.decode(p.data(), p.size(), b);
        take();
    }
    check(!want.empty() && want == got && equal_channels && !dec.stereo(),
          std::string("a mono stream is bit for bit a one-channel decoder's, L = R") +
              (lose ? ", with losses" : ""));
}

void change() {
    StereoDecoder dec(config(1, 32000));
    std::vector<float> all, lr;
    const auto play = [&](const std::vector<std::vector<uint8_t>>& pk) {
        for (const auto& p : pk) {
            (void)dec.decode(p.data(), p.size(), lr);
            all.insert(all.end(), lr.begin(), lr.end());
        }
    };
    play(packets(1, 0, 50, 700.0, 0.0));
    check(!dec.stereo(), "mono packets: the stream is mono");
    play(packets(2, 50, 100, 1000.0, 1500.0));
    check(dec.stereo(), "two-channel packets: the stream is stereo");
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
    check(!dec.stereo() && level(all, 0, 700.0, end, 9600) > 0.3 &&
              level(all, 1, 700.0, end, 9600) > 0.3,
          "back to mono: the same sound on both sides, and the stream reads mono");
    check(all.size() == 2u * 250u * 960u, "no frame added or lost by the changes");
}

void device() {
    RingBuffer a(64), b(64);
    const float one[4] = {0.5f, -0.25f, 0.9f, 0.1f};
    const float two[2] = {0.25f, 0.25f};
    a.write(one, 4);
    b.write(two, 2);
    RingBuffer* rings[2] = {&a, &b};
    float lr[6], scratch[6];
    const size_t most = ringsReadMixedFrames(rings, 2, lr, 3, scratch);
    check(most == 2 && lr[0] == 0.75f && lr[1] == 0.0f && lr[2] == 0.9f && lr[3] == 0.1f &&
              lr[4] == 0.f && lr[5] == 0.f,
          "rings of L, R frames add channel by channel");
    float m[3], quad[12];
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
    ParsedFrame f;
    f.crc_ok = true;
    for (const auto& p : packets(2, 0, 3, 1000.0, 1500.0)) {
        ParsedFrame::Packet s;
        s.stream_id = 5;
        s.data = p;
        f.packets.push_back(s);
    }
    streams.onParsedFrame(f);
    check(streams.rxAvailable(5) == 3 * 960 && streams.rxStereo(5),
          "a stream that is not enabled here is heard, in stereo");
}
} // namespace

int main() {
    monoExact(false);
    monoExact(true);
    change();
    device();
    unlisted();
    std::printf("%s\n", g_failed ? "FAILED" : "all passed");
    return g_failed ? 1 : 0;
}
