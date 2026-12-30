/**
 * @file sample_convert_test.cpp
 * @brief sample_convert.hpp: float to driver format and back. Pure, no device.
 */
#include "sample_convert.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    if (ok) {
        ++g_pass;
    } else {
        ++g_fail;
        std::printf("  FAIL: %s\n", what);
    }
}

using gw::DeviceSampleFormat;

} // namespace

int main() {
    std::printf("=== Sample conversion ===\n");

    // Every code of the format goes to float and back to the same bytes.
    {
        const size_t n16 = 65536;
        std::vector<uint8_t> b16(n16 * 2), r16(n16 * 2);
        for (size_t i = 0; i < n16; ++i) {
            const uint16_t u = static_cast<uint16_t>(i);
            b16[2 * i] = static_cast<uint8_t>(u);
            b16[2 * i + 1] = static_cast<uint8_t>(u >> 8);
        }
        std::vector<float> f(n16);
        gw::deviceToFloat(b16.data(), n16, DeviceSampleFormat::S16, f.data());
        const size_t clamped = gw::floatToDevice(f.data(), n16, DeviceSampleFormat::S16, r16.data());
        size_t bad = 0;
        for (size_t i = 0; i < n16 * 2; ++i) bad += (b16[i] != r16[i]);
        std::printf("  S16: %zu byte mismatches, %zu clamps\n", bad, clamped);
        check(bad == 0 && clamped == 0, "every s16 code round-trips bit for bit");
    }
    {
        const size_t n24 = 16777216;
        std::vector<uint8_t> b24(n24 * 3), r24(n24 * 3), b32(n24 * 4), r32(n24 * 4);
        for (size_t i = 0; i < n24; ++i) {
            const uint32_t u = static_cast<uint32_t>(i);
            b24[3 * i]     = static_cast<uint8_t>(u);
            b24[3 * i + 1] = static_cast<uint8_t>(u >> 8);
            b24[3 * i + 2] = static_cast<uint8_t>(u >> 16);
            const uint32_t w = u << 8;
            b32[4 * i]     = static_cast<uint8_t>(w);
            b32[4 * i + 1] = static_cast<uint8_t>(w >> 8);
            b32[4 * i + 2] = static_cast<uint8_t>(w >> 16);
            b32[4 * i + 3] = static_cast<uint8_t>(w >> 24);
        }
        std::vector<float> f(n24);
        gw::deviceToFloat(b24.data(), n24, DeviceSampleFormat::S24, f.data());
        size_t clamped = gw::floatToDevice(f.data(), n24, DeviceSampleFormat::S24, r24.data());
        size_t bad = 0;
        for (size_t i = 0; i < n24 * 3; ++i) bad += (b24[i] != r24[i]);
        std::printf("  S24: %zu byte mismatches, %zu clamps\n", bad, clamped);
        check(bad == 0 && clamped == 0, "every s24 code round-trips bit for bit");

        std::vector<float> g(n24);
        gw::deviceToFloat(b32.data(), n24, DeviceSampleFormat::S24in32, g.data());
        check(std::memcmp(f.data(), g.data(), n24 * sizeof(float)) == 0,
              "s24in32 and s24 give the same floats for the same codes");
        clamped = gw::floatToDevice(g.data(), n24, DeviceSampleFormat::S24in32, r32.data());
        bad = 0;
        for (size_t i = 0; i < n24 * 4; ++i) bad += (b32[i] != r32[i]);
        std::printf("  S24in32: %zu byte mismatches, %zu clamps\n", bad, clamped);
        check(bad == 0 && clamped == 0, "every s24in32 code round-trips bit for bit");
    }

    // Byte layout.
    {
        const float x = static_cast<float>(0x123456) / 8388608.0f;
        uint8_t b[4] = {0xAA, 0xAA, 0xAA, 0xAA};
        gw::floatToDevice(&x, 1, DeviceSampleFormat::S24, b);
        check(b[0] == 0x56 && b[1] == 0x34 && b[2] == 0x12 && b[3] == 0xAA,
              "s24 of 0x123456 is bytes 56 34 12");
        uint8_t c[4] = {0xAA, 0xAA, 0xAA, 0xAA};
        gw::floatToDevice(&x, 1, DeviceSampleFormat::S24in32, c);
        check(c[0] == 0x00 && c[1] == 0x56 && c[2] == 0x34 && c[3] == 0x12,
              "s24in32 of 0x123456 is bytes 00 56 34 12");
        const float y = -2.0f / 8388608.0f;   // code -2
        uint8_t d[3];
        gw::floatToDevice(&y, 1, DeviceSampleFormat::S24, d);
        check(d[0] == 0xFE && d[1] == 0xFF && d[2] == 0xFF, "s24 of -2 is bytes FE FF FF");
        float back = 0.f;
        gw::deviceToFloat(d, 1, DeviceSampleFormat::S24, &back);
        check(back == y, "a negative s24 code sign-extends on the way back");
        const uint8_t e[2] = {0x00, 0x80};   // int16 -32768
        gw::deviceToFloat(e, 1, DeviceSampleFormat::S16, &back);
        check(back == -1.0f, "s16 -32768 reads as -1.0");
        const uint8_t g[4] = {0x34, 0x12, 0x00, 0x80};   // low byte kept
        gw::deviceToFloat(g, 1, DeviceSampleFormat::S24in32, &back);
        const float want = static_cast<float>(static_cast<int32_t>(0x80001234u)) / 2147483648.0f;
        check(back == want, "s24in32 keeps a non-zero low byte");
        check(gw::bytesPerSample(DeviceSampleFormat::S16) == 2 &&
              gw::bytesPerSample(DeviceSampleFormat::S24) == 3 &&
              gw::bytesPerSample(DeviceSampleFormat::S24in32) == 4 &&
              gw::bytesPerSample(DeviceSampleFormat::S32) == 4 &&
              gw::bytesPerSample(DeviceSampleFormat::F32) == 4 &&
              gw::bytesPerSample(DeviceSampleFormat::None) == 0,
              "bytes per sample");
    }

    // Rounding: exactly half a 24-bit step goes to the even code.
    {
        // x = (2k + 1) / 2^24 is half way between codes k and k + 1.
        struct Row { int32_t k; int32_t even; };
        const Row rows[] = { {0, 0}, {1, 2}, {2, 2}, {3, 4}, {-1, 0}, {-2, -2}, {-3, -2},
                             {1000, 1000}, {1001, 1002}, {8388605, 8388606} };
        bool ok = true;
        for (const Row& r : rows) {
            const float x = static_cast<float>(2 * r.k + 1) / 16777216.0f;
            uint8_t b[3];
            gw::floatToDevice(&x, 1, DeviceSampleFormat::S24, b);
            uint32_t u = b[0] | (b[1] << 8) | (b[2] << 16);
            const int32_t q = (u & 0x800000u) ? static_cast<int32_t>(u | 0xFF000000u)
                                              : static_cast<int32_t>(u);
            if (q != r.even) {
                ok = false;
                std::printf("  half step k=%d gave %d, want %d\n", r.k, q, r.even);
            }
        }
        check(ok, "a half step rounds to the even code");
    }

    // Clamping.
    {
        auto code24 = [](const uint8_t* b) {
            const uint32_t u = b[0] | (b[1] << 8) | (b[2] << 16);
            return (u & 0x800000u) ? static_cast<int32_t>(u | 0xFF000000u)
                                   : static_cast<int32_t>(u);
        };
        uint8_t b[3];
        float x = 1.0f;
        size_t n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S24, b);
        check(code24(b) == 8388607 && n == 1, "s24 of +1.0 is 8388607 and counts 1");
        x = -1.0f;
        n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S24, b);
        check(code24(b) == -8388608 && n == 0, "s24 of -1.0 is -8388608 and counts 0");
        x = 1.5f;
        n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S24, b);
        check(code24(b) == 8388607 && n == 1, "s24 of 1.5 clamps and counts 1");
        x = -1.5f;
        n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S24, b);
        check(code24(b) == -8388608 && n == 1, "s24 of -1.5 clamps and counts 1");
        x = std::numeric_limits<float>::quiet_NaN();
        n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S24, b);
        check(code24(b) == 0 && n == 1, "s24 of NaN is 0 and counts 1");
        x = std::numeric_limits<float>::infinity();
        n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S24, b);
        check(code24(b) == 8388607 && n == 1, "s24 of +inf clamps and counts 1");

        uint8_t s[2];
        x = 1.0f;
        n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S16, s);
        check(s[0] == 0xFF && s[1] == 0x7F && n == 1, "s16 of +1.0 is 32767 and counts 1");
        x = -1.0f;
        n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S16, s);
        check(s[0] == 0x00 && s[1] == 0x80 && n == 0, "s16 of -1.0 is -32768 and counts 0");

        uint8_t w[4];
        x = 1.0f;
        n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S24in32, w);
        check(w[0] == 0x00 && w[1] == 0xFF && w[2] == 0xFF && w[3] == 0x7F && n == 1,
              "s24in32 of +1.0 is 7FFFFF00 and counts 1");

        // F32: copy; over 1 clamps and counts, NaN is 0 and counts.
        const float in[5] = {0.25f, 1.0f, 2.0f, -3.0f, std::numeric_limits<float>::quiet_NaN()};
        float out[5];
        n = gw::floatToDevice(in, 5, DeviceSampleFormat::F32, reinterpret_cast<uint8_t*>(out));
        check(out[0] == 0.25f && out[1] == 1.0f && out[2] == 1.0f && out[3] == -1.0f &&
              out[4] == 0.0f && n == 3, "f32 clamps to [-1, 1], NaN to 0, counts 3");
        float back[5];
        gw::deviceToFloat(reinterpret_cast<const uint8_t*>(out), 5, DeviceSampleFormat::F32, back);
        check(std::memcmp(out, back, sizeof(out)) == 0, "f32 reads back unchanged");

        // None writes nothing.
        uint8_t z[4] = {1, 2, 3, 4};
        n = gw::floatToDevice(in, 5, DeviceSampleFormat::None, z);
        check(n == 0 && z[0] == 1 && z[3] == 4, "format None writes nothing");
    }

    // S32: x = q / 2^23 maps to int32 q * 256 exactly.
    {
        uint32_t state = 12345u;
        auto next = [&state]() {
            state = state * 1664525u + 1013904223u;
            return state;
        };
        bool ok = true;
        size_t total_clamped = 0;
        for (int i = 0; i < 1000; ++i) {
            const int32_t q = static_cast<int32_t>((next() >> 8) & 0xFFFFFFu) - 8388608;
            const float x = static_cast<float>(q) / 8388608.0f;
            uint8_t b[4];
            total_clamped += gw::floatToDevice(&x, 1, DeviceSampleFormat::S32, b);
            const int32_t v = static_cast<int32_t>(b[0] | (b[1] << 8) | (b[2] << 16) |
                                                   (static_cast<uint32_t>(b[3]) << 24));
            if (v != q * 256) ok = false;
            float back = 0.f;
            gw::deviceToFloat(b, 1, DeviceSampleFormat::S32, &back);
            if (back != x) ok = false;
        }
        check(ok && total_clamped == 0, "s32 of q / 2^23 is q * 256 and reads back exactly");
        uint8_t b[4];
        float x = 1.0f;
        size_t n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S32, b);
        check(b[0] == 0xFF && b[1] == 0xFF && b[2] == 0xFF && b[3] == 0x7F && n == 1,
              "s32 of +1.0 clamps to 2^31 - 1 and counts 1");
        x = -1.0f;
        n = gw::floatToDevice(&x, 1, DeviceSampleFormat::S32, b);
        check(b[0] == 0 && b[1] == 0 && b[2] == 0 && b[3] == 0x80 && n == 0,
              "s32 of -1.0 is -2^31 and counts 0");
    }

    std::printf("\n--- sample_convert_test: %d passed, %d failed ---\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
