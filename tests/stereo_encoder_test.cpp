/**
 * @file stereo_encoder_test.cpp
 * @brief Mid and Side packets out of a stereo program, through real decoders.
 */
#include "stereo_encoder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace gw;

namespace {

int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) std::printf("  [PASS] %s\n", msg);                           \
        else { ++g_failed; std::printf("  [FAIL] %s\n", msg); }                \
    } while (0)

constexpr double kPi = 3.14159265358979323846;

void testOne(float frame_ms, OpusContentType content) {
    std::printf("\n=== %.0f ms, %s ===\n", frame_ms,
                content == OpusContentType::Voice ? "voice" : "music");
    OpusConfig cfg;
    cfg.frame_ms = frame_ms;
    cfg.content = content;
    StereoEncoder enc(cfg, 48000, 16000);
    OpusConfig mono = cfg;
    mono.bitrate = 48000;
    OpusAudioEncoder plain(mono);
    OpusAudioDecoder mid_dec(mono), side_dec(mono);

    const size_t n = enc.frameSamples();
    const size_t frames = static_cast<size_t>(6000.0f / frame_ms);
    std::vector<float> in(2 * n), m(n), pcm;
    std::vector<uint8_t> ref;
    StereoFrame f;
    bool same_mid = true, numbers = true, decoded = true;
    size_t one_byte = 0, one_byte_loud = 0, other_marker = 0, two_bytes = 0;
    double left_e = 0, right_e = 0, quiet_peak = 0, loud_e = 0;
    size_t t = 0;
    for (size_t k = 0; k < frames; ++k) {
        // 2 s left only, 3 s the same in both (no Side), 1 s left only.
        const float ms = k * frame_ms;
        const bool centered = ms >= 2000 && ms < 5000;
        for (size_t i = 0; i < n; ++i, ++t) {
            const float v = static_cast<float>(0.4 * std::sin(2 * kPi * 440 * t / 48000.0));
            in[2 * i] = v;
            in[2 * i + 1] = centered ? v : 0.0f;
            m[i] = 0.5f * (in[2 * i] + in[2 * i + 1]);
        }
        numbers = numbers && enc.encode(in.data(), f) && f.pair == k;
        plain.encode(m.data(), ref);
        same_mid = same_mid && ref == f.mid;
        std::vector<float> mid_pcm;
        decoded = decoded && mid_dec.decode(f.mid.data(), f.mid.size(), mid_pcm) == n;
        two_bytes += f.side.size() == 2;
        if (f.side.size() == 1) {
            // A marker, which no Opus decoder is given.
            if (one_byte == 0)
                for (float v : pcm) quiet_peak = std::max(quiet_peak, std::fabs(static_cast<double>(v)));
            ++one_byte;
            if (!centered) ++one_byte_loud;
            if (f.side[0] != kCarrierSideSilent) ++other_marker;
            pcm.assign(n, 0.0f);
        } else {
            decoded = decoded && side_dec.decode(f.side.data(), f.side.size(), pcm) == n;
        }
        if (!decoded) break;
        if (ms >= 1000 && ms < 2000) {
            for (size_t i = 0; i < n; ++i) {
                left_e += std::pow(mid_pcm[i] + pcm[i], 2.0);
                right_e += std::pow(mid_pcm[i] - pcm[i], 2.0);
                loud_e += std::pow(pcm[i], 2.0);
            }
        }
    }
    std::printf("  1-byte Side packets %zu, the last Opus packet before them decodes to peak %.2g\n",
                one_byte, quiet_peak);
    std::printf("  left alone: right is %.1f dB down\n", 10 * std::log10(left_e / right_e));
    CHECK(numbers, "packets carry the frame count");
    CHECK(same_mid, "the Mid is byte for byte a mono stream fed (L + R) / 2");
    CHECK(decoded, "every packet decodes to one frame");
    CHECK(left_e > 31.6 * right_e && loud_e > 1.0, "left stays left");
    CHECK(one_byte >= static_cast<size_t>(2500.0f / frame_ms) && one_byte_loud == 0,
          "a silent Side costs one byte, a sounding one never");
    CHECK(other_marker == 0 && two_bytes == 0, "that byte is the marker of a silent Side");
    CHECK(quiet_peak < 1e-3, "the decoder is silent before the first marker");
}

} // namespace

int main() {
    for (float ms : {10.0f, 20.0f, 40.0f, 60.0f}) {
        testOne(ms, OpusContentType::Music);
        testOne(ms, OpusContentType::Voice);
    }
    CHECK(pairPacketFlags(PacketRole::Side, 70, false) == 2 &&
          pairPacketFlags(PacketRole::Mid, 70, false) == 1 &&
          pairPacketFlags(PacketRole::Side, 70, true) == kPairFlagSequence[6],
          "flags: the role, or the sequence in a layered mode");
    std::printf("\n%d failed\n", g_failed);
    return g_failed ? 1 : 0;
}
