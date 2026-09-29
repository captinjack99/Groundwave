/**
 * @file wav_io.hpp
 * @brief Minimal WAV file reader/writer.
 *
 * Header-only, no external dependencies. Used by CLI tools to ingest and
 * emit WAV files without pulling in libsndfile.
 *
 * Read support: WAVE_FORMAT_PCM (0x0001) at 16, 24 or 32 bits,
 * WAVE_FORMAT_IEEE_FLOAT (0x0003) at 32 bits, and WAVE_FORMAT_EXTENSIBLE
 * (0xFFFE) wrapping either of those (the SubFormat GUID's leading uint16 is
 * the plain format tag). Everything else is rejected with a message that
 * names the tag and bit depth, so a caller can tell "unsupported encoding"
 * from "missing file" or "truncated chunk".
 *
 * Write support: 16-bit PCM.
 */
#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace gw {
namespace wav {

struct WavInfo {
    uint32_t sample_rate = 0;
    uint16_t channels    = 0;
    uint16_t bits        = 0;     ///< 16, 24 or 32
    uint32_t num_frames  = 0;     ///< Frames (samples per channel)
    bool     is_float    = false;
    /// True when the file used WAVE_FORMAT_EXTENSIBLE and `bits`/`is_float`
    /// were taken from its SubFormat GUID rather than from wFormatTag.
    bool     extensible  = false;
};

inline uint32_t le32(const uint8_t* p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
           (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

inline uint16_t le16(const uint8_t* p) {
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

inline void put32(std::vector<uint8_t>& v, uint32_t x) {
    v.push_back(uint8_t(x));
    v.push_back(uint8_t(x >> 8));
    v.push_back(uint8_t(x >> 16));
    v.push_back(uint8_t(x >> 24));
}

inline void put16(std::vector<uint8_t>& v, uint16_t x) {
    v.push_back(uint8_t(x));
    v.push_back(uint8_t(x >> 8));
}

namespace detail {

inline bool fail(std::string* error, const std::string& why) {
    if (error) *error = why;
    return false;
}

/// Sign-extend a 24-bit little-endian sample to int32.
inline int32_t s24(const uint8_t* p) {
    uint32_t u = uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16);
    if (u & 0x800000u) u |= 0xFF000000u;
    return static_cast<int32_t>(u);
}

} // namespace detail

/** Read a WAV file as interleaved float samples in [-1, 1].
 *
 *  @param error  Optional; on failure receives a sentence naming the reason
 *                (missing file, bad magic, truncated chunk, unsupported
 *                encoding). Callers print this instead of a generic
 *                "failed to read", which cannot distinguish the cases. */
inline bool readFloat(const std::string& path, std::vector<float>& out,
                      WavInfo& info, std::string* error = nullptr) {
    using detail::fail;
    if (error) error->clear();

    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return fail(error, "cannot open '" + path + "'");
    std::fseek(f, 0, SEEK_END);
    long fsize = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (fsize < 44) {
        std::fclose(f);
        return fail(error, "'" + path + "' is too short to be a WAV file");
    }
    std::vector<uint8_t> buf(static_cast<size_t>(fsize));
    if (std::fread(buf.data(), 1, buf.size(), f) != buf.size()) {
        std::fclose(f);
        return fail(error, "short read on '" + path + "'");
    }
    std::fclose(f);
    if (std::memcmp(buf.data(), "RIFF", 4) != 0 ||
        std::memcmp(buf.data() + 8, "WAVE", 4) != 0) {
        return fail(error, "'" + path + "' is not a RIFF/WAVE file");
    }

    size_t pos = 12;
    bool fmt_seen = false;
    uint16_t fmt_code = 0;      // wFormatTag as written in the file
    uint16_t eff_code = 0;      // effective tag (unwrapped from EXTENSIBLE)
    size_t data_off = 0, data_len = 0;
    while (pos + 8 <= buf.size()) {
        uint32_t cklen = le32(&buf[pos + 4]);
        if (std::memcmp(&buf[pos], "fmt ", 4) == 0) {
            // Need at least 24 bytes from `pos` to read through the
            // bits-per-sample field; bail on a truncated fmt chunk rather
            // than reading past the buffer.
            if (pos + 24 > buf.size())
                return fail(error, "truncated 'fmt ' chunk in '" + path + "'");
            fmt_code      = le16(&buf[pos + 8]);
            info.channels = le16(&buf[pos + 10]);
            info.sample_rate = le32(&buf[pos + 12]);
            info.bits     = le16(&buf[pos + 22]);
            eff_code      = fmt_code;
            if (fmt_code == 0xFFFEu) {
                // WAVE_FORMAT_EXTENSIBLE: cbSize (2B) then
                // wValidBitsPerSample (2B), dwChannelMask (4B) and a
                // 16-byte SubFormat GUID whose leading uint16 is the plain
                // format tag. That places the tag at fmt-data offset 24,
                // i.e. `pos + 32`.
                const uint16_t cb_size =
                    (pos + 26 <= buf.size()) ? le16(&buf[pos + 24]) : 0;
                if (cklen < 40 || cb_size < 22 || pos + 34 > buf.size())
                    return fail(error,
                        "'" + path + "' declares WAVE_FORMAT_EXTENSIBLE but "
                        "its 'fmt ' chunk has no SubFormat GUID");
                eff_code = le16(&buf[pos + 32]);
                info.extensible = true;
            }
            info.is_float = (eff_code == 3);
            fmt_seen = true;
        } else if (std::memcmp(&buf[pos], "data", 4) == 0) {
            data_off = pos + 8;
            // CRITICAL: clamp the chunk-declared length to what the file
            // actually contains. A malformed/truncated WAV can declare a
            // huge `data` length; trusting it drives an out-of-bounds heap
            // read in the sample-conversion loop below.
            size_t avail = (data_off <= buf.size()) ? buf.size() - data_off : 0;
            data_len = std::min<size_t>(cklen, avail);
            break;
        }
        // Advance by the chunk — RIFF chunks are WORD-aligned, so an
        // odd-sized chunk is followed by one pad byte (legal WAVs with an
        // odd-length LIST/bext chunk before `data` misparsed without it).
        // Guard against an overflowing/garbage cklen that would wrap or
        // stall the walk.
        size_t next = pos + 8 + static_cast<size_t>(cklen) + (cklen & 1u);
        if (next <= pos) break;           // overflow / zero-progress guard
        pos = next;
    }
    if (!fmt_seen) return fail(error, "no 'fmt ' chunk in '" + path + "'");
    if (data_off == 0) return fail(error, "no 'data' chunk in '" + path + "'");

    const size_t bytes_per_sample = info.bits / 8u;
    if (bytes_per_sample == 0)
        return fail(error, "'" + path + "' declares 0 bits per sample");

    const bool supported =
        (eff_code == 1 && (info.bits == 16 || info.bits == 24 || info.bits == 32)) ||
        (eff_code == 3 && info.bits == 32);
    if (!supported) {
        char msg[224];
        std::snprintf(msg, sizeof(msg),
            "unsupported WAV encoding in '%s': format tag 0x%04X%s at %u bits "
            "(supported: PCM 16/24/32-bit, IEEE float 32-bit, either plain or "
            "inside WAVE_FORMAT_EXTENSIBLE)",
            path.c_str(), static_cast<unsigned>(eff_code),
            info.extensible ? " (via WAVE_FORMAT_EXTENSIBLE)" : "",
            static_cast<unsigned>(info.bits));
        return fail(error, msg);
    }

    const size_t total_samples = data_len / bytes_per_sample;
    info.num_frames = static_cast<uint32_t>(
        total_samples / std::max<uint16_t>(1, info.channels));
    out.resize(total_samples);

    // Sample bytes are copied, never aliased: `data_off` is only guaranteed
    // to be 2-byte aligned, so a reinterpret_cast to int32_t/float would be
    // an unaligned access.
    const uint8_t* src = buf.data() + data_off;
    if (eff_code == 1 && info.bits == 16) {
        const float scale = 1.0f / 32768.0f;
        for (size_t i = 0; i < total_samples; ++i) {
            int16_t v;
            std::memcpy(&v, src + i * 2, sizeof(v));
            out[i] = static_cast<float>(v) * scale;
        }
    } else if (eff_code == 1 && info.bits == 24) {
        const float scale = 1.0f / 8388608.0f;   // 2^23
        for (size_t i = 0; i < total_samples; ++i)
            out[i] = static_cast<float>(detail::s24(src + i * 3)) * scale;
    } else if (eff_code == 1 && info.bits == 32) {
        const float scale = 1.0f / 2147483648.0f;   // 2^31
        for (size_t i = 0; i < total_samples; ++i) {
            int32_t v;
            std::memcpy(&v, src + i * 4, sizeof(v));
            out[i] = static_cast<float>(v) * scale;
        }
    } else {   // eff_code == 3, 32-bit float
        std::memcpy(out.data(), src, total_samples * sizeof(float));
    }
    return true;
}

/** Write float samples [-1, 1] as 16-bit PCM WAV.
 *
 *  Every write and the close are checked. On any I/O failure the partial
 *  file is removed and false is returned with a reason in `error`, so a
 *  caller cannot report success over a truncated output (a full disk, a
 *  removed stick, a quota hit). */
inline bool writeFloat16(const std::string& path, const float* pcm,
                         size_t num_samples, uint32_t sample_rate,
                         uint16_t channels, std::string* error = nullptr) {
    using detail::fail;
    if (error) error->clear();
    if (channels == 0) return fail(error, "channel count must be non-zero");

    std::vector<uint8_t> hdr;
    hdr.reserve(44);
    uint32_t data_bytes = static_cast<uint32_t>(num_samples * sizeof(int16_t));
    uint32_t fmt_size = 16;
    uint32_t total_size = 4 + (8 + fmt_size) + (8 + data_bytes);
    hdr.insert(hdr.end(), {'R','I','F','F'});
    put32(hdr, total_size);
    hdr.insert(hdr.end(), {'W','A','V','E'});
    hdr.insert(hdr.end(), {'f','m','t',' '});
    put32(hdr, fmt_size);
    put16(hdr, 1);                              // PCM
    put16(hdr, channels);
    put32(hdr, sample_rate);
    uint16_t block_align = static_cast<uint16_t>(channels * sizeof(int16_t));
    put32(hdr, sample_rate * block_align);
    put16(hdr, block_align);
    put16(hdr, 16);
    hdr.insert(hdr.end(), {'d','a','t','a'});
    put32(hdr, data_bytes);

    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return fail(error, "cannot create '" + path + "'");

    auto abort_write = [&](const char* what) {
        std::fclose(f);
        std::remove(path.c_str());
        return fail(error, std::string(what) + " while writing '" + path + "'");
    };

    if (std::fwrite(hdr.data(), 1, hdr.size(), f) != hdr.size())
        return abort_write("short write of the WAV header");

    std::vector<int16_t> i16(num_samples);
    for (size_t i = 0; i < num_samples; ++i) {
        float v = std::max(-1.f, std::min(1.f, pcm[i]));
        i16[i] = static_cast<int16_t>(v * 32767.f);
    }
    if (num_samples > 0 &&
        std::fwrite(i16.data(), sizeof(int16_t), num_samples, f) != num_samples)
        return abort_write("short write of the sample data");

    if (std::fclose(f) != 0) {
        std::remove(path.c_str());
        return fail(error, "close failed (data may not have reached the disk) "
                           "for '" + path + "'");
    }
    return true;
}

} // namespace wav
} // namespace gw
