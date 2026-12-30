/**
 * @file sample_convert.hpp
 * @brief Float to device sample formats and back, for the radio path.
 *
 * Pure and header-only: no device, no platform header. A driver takes the
 * radio audio in one of a few integer or float formats; these functions move
 * a block of samples between that format and the engine's float samples.
 *
 * Deterministic: round half to even (std::nearbyint in the default rounding
 * mode), clamp to the format's range, no dither. Every integer code q maps to
 * the float q / 2^(N-1) and back to q exactly for N = 16 and 24 (S16, S24,
 * S24in32), so a pattern made of such values crosses a bit-transparent device
 * unchanged. The multiply-and-round runs in float for S16 and S24 (x * 2^k is
 * exact in float, so nearbyint sees the exact product) and in double for S32.
 *
 * Why no dither: the transmit signal is a wideband, noise-like waveform whose
 * quantization error is not correlated with the signal at any level the
 * engine sends. At 24 bits the step is 2^-23 of full scale (about -138 dBFS)
 * and at 16 bits about -90 dBFS, both far below the receiver's noise floor
 * and the analog stages after the converter. Dither would only add noise and
 * would defeat a bit-exact check of the path.
 *
 * Mapping (little-endian bytes):
 *   S16      float to device: q = nearbyint(x * 32768), clamp [-32768, 32767],
 *                             int16.     device to float: q / 32768.
 *   S24      float to device: q = nearbyint(x * 8388608), clamp
 *                             [-8388608, 8388607], 3 bytes.
 *                             device to float: sign-extend, q / 8388608.
 *   S24in32  float to device: q as S24, stored as int32 q * 256 (left-
 *                             justified, low byte 0).
 *                             device to float: int32 / 2147483648 (a non-zero
 *                             low byte from the driver is kept, not masked).
 *   S32      float to device: q = nearbyint(double(x) * 2147483648), clamp
 *                             [-2^31, 2^31 - 1].
 *                             device to float: int32 / 2147483648 (a float
 *                             keeps 24 bits).
 *   F32      float to device: copy, clamped to [-1, 1], NaN written as 0,
 *                             both counted.  device to float: copy.
 */
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace gw {

/// Sample formats a driver takes; bit positions in DeviceRateCaps::formats.
enum class DeviceSampleFormat : uint8_t { None = 0, S16 = 1, S24 = 2, S24in32 = 3, S32 = 4, F32 = 5 };

constexpr uint32_t formatBit(DeviceSampleFormat f) { return 1u << static_cast<unsigned>(f); }

/// Bytes one sample takes in the format: 2, 3, 4, 4, 4; 0 for None.
inline size_t bytesPerSample(DeviceSampleFormat f) {
    switch (f) {
        case DeviceSampleFormat::S16:     return 2;
        case DeviceSampleFormat::S24:     return 3;
        case DeviceSampleFormat::S24in32: return 4;
        case DeviceSampleFormat::S32:     return 4;
        case DeviceSampleFormat::F32:     return 4;
        case DeviceSampleFormat::None:    break;
    }
    return 0;
}

namespace detail {

/// x * scale rounded half to even and clamped to [lo, hi] as an integer.
/// NaN gives 0. `clamped` is incremented for a NaN or an out-of-range value.
inline int32_t quantizeFloat(float x, float scale, int32_t lo, int32_t hi, size_t& clamped) {
    if (std::isnan(x)) { ++clamped; return 0; }
    const float p = std::nearbyint(x * scale);
    if (p > static_cast<float>(hi)) { ++clamped; return hi; }
    if (p < static_cast<float>(lo)) { ++clamped; return lo; }
    return static_cast<int32_t>(p);
}

inline void putLE16(uint8_t* o, uint32_t v) {
    o[0] = static_cast<uint8_t>(v);
    o[1] = static_cast<uint8_t>(v >> 8);
}
inline void putLE24(uint8_t* o, uint32_t v) {
    o[0] = static_cast<uint8_t>(v);
    o[1] = static_cast<uint8_t>(v >> 8);
    o[2] = static_cast<uint8_t>(v >> 16);
}
inline void putLE32(uint8_t* o, uint32_t v) {
    o[0] = static_cast<uint8_t>(v);
    o[1] = static_cast<uint8_t>(v >> 8);
    o[2] = static_cast<uint8_t>(v >> 16);
    o[3] = static_cast<uint8_t>(v >> 24);
}
inline uint32_t getLE32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

} // namespace detail

/// Float samples to the driver format. `out` holds samples * bytesPerSample(f)
/// bytes. Returns the number of samples clamped (|x| beyond the largest code,
/// or NaN, which is written as 0). DeviceSampleFormat::None writes nothing and
/// returns 0.
inline size_t floatToDevice(const float* in, size_t samples, DeviceSampleFormat f, uint8_t* out) {
    size_t clamped = 0;
    switch (f) {
        case DeviceSampleFormat::S16:
            for (size_t i = 0; i < samples; ++i) {
                const int32_t q = detail::quantizeFloat(in[i], 32768.0f, -32768, 32767, clamped);
                detail::putLE16(out + 2 * i, static_cast<uint32_t>(q));
            }
            break;
        case DeviceSampleFormat::S24:
            for (size_t i = 0; i < samples; ++i) {
                const int32_t q = detail::quantizeFloat(in[i], 8388608.0f, -8388608, 8388607, clamped);
                detail::putLE24(out + 3 * i, static_cast<uint32_t>(q));
            }
            break;
        case DeviceSampleFormat::S24in32:
            for (size_t i = 0; i < samples; ++i) {
                const int32_t q = detail::quantizeFloat(in[i], 8388608.0f, -8388608, 8388607, clamped);
                detail::putLE32(out + 4 * i, static_cast<uint32_t>(q) << 8);
            }
            break;
        case DeviceSampleFormat::S32:
            for (size_t i = 0; i < samples; ++i) {
                const float x = in[i];
                int32_t q;
                if (std::isnan(x)) {
                    ++clamped; q = 0;
                } else {
                    const double p = std::nearbyint(static_cast<double>(x) * 2147483648.0);
                    if (p > 2147483647.0)        { ++clamped; q = INT32_MAX; }
                    else if (p < -2147483648.0)  { ++clamped; q = INT32_MIN; }
                    else                         { q = static_cast<int32_t>(p); }
                }
                detail::putLE32(out + 4 * i, static_cast<uint32_t>(q));
            }
            break;
        case DeviceSampleFormat::F32:
            for (size_t i = 0; i < samples; ++i) {
                float x = in[i];
                if (std::isnan(x))   { ++clamped; x = 0.f; }
                else if (x > 1.f)    { ++clamped; x = 1.f; }
                else if (x < -1.f)   { ++clamped; x = -1.f; }
                std::memcpy(out + 4 * i, &x, 4);
            }
            break;
        case DeviceSampleFormat::None:
            break;
    }
    return clamped;
}

/// Driver samples to float. `in` holds samples * bytesPerSample(f) bytes.
/// DeviceSampleFormat::None writes nothing.
inline void deviceToFloat(const uint8_t* in, size_t samples, DeviceSampleFormat f, float* out) {
    switch (f) {
        case DeviceSampleFormat::S16:
            for (size_t i = 0; i < samples; ++i) {
                const uint32_t u = static_cast<uint32_t>(in[2 * i]) |
                                   (static_cast<uint32_t>(in[2 * i + 1]) << 8);
                const int32_t q = static_cast<int16_t>(static_cast<uint16_t>(u));
                out[i] = static_cast<float>(q) / 32768.0f;
            }
            break;
        case DeviceSampleFormat::S24:
            for (size_t i = 0; i < samples; ++i) {
                const uint8_t* p = in + 3 * i;
                const uint32_t u = static_cast<uint32_t>(p[0]) |
                                   (static_cast<uint32_t>(p[1]) << 8) |
                                   (static_cast<uint32_t>(p[2]) << 16);
                const int32_t q = (u & 0x800000u) ? static_cast<int32_t>(u | 0xFF000000u)
                                                  : static_cast<int32_t>(u);
                out[i] = static_cast<float>(q) / 8388608.0f;
            }
            break;
        case DeviceSampleFormat::S24in32:
        case DeviceSampleFormat::S32:
            for (size_t i = 0; i < samples; ++i) {
                const int32_t q = static_cast<int32_t>(detail::getLE32(in + 4 * i));
                out[i] = static_cast<float>(q) / 2147483648.0f;
            }
            break;
        case DeviceSampleFormat::F32:
            for (size_t i = 0; i < samples; ++i) std::memcpy(&out[i], in + 4 * i, 4);
            break;
        case DeviceSampleFormat::None:
            break;
    }
}

} // namespace gw
