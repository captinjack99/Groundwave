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
 *
 * A RIFF file states its sizes in 32 bits, so a WAV holds at most 4 GiB;
 * larger files are refused (RF64 is neither read nor written). Offsets are
 * 64-bit: Windows' `long`, and so std::ftell, stops at 2 GiB.
 */
#pragma once

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <new>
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
    /// Frames the `data` chunk says it holds. More than `num_frames` means the
    /// file is cut off. 0 when the header does not say (a size of 0xFFFFFFFF,
    /// which programs that write to a pipe leave behind).
    uint32_t declared_frames = 0;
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

/// The largest RIFF file: its 8-byte header and the 32-bit size it states.
inline constexpr uint64_t kMaxRiffBytes = 8ull + 0xFFFFFFFFull;

inline bool seek64(std::FILE* f, uint64_t pos) {
#ifdef _WIN32
    return _fseeki64(f, static_cast<long long>(pos), SEEK_SET) == 0;
#else
    return fseeko(f, static_cast<off_t>(pos), SEEK_SET) == 0;
#endif
}

/// Length of an open file in bytes, or -1.
inline long long size64(std::FILE* f) {
#ifdef _WIN32
    if (_fseeki64(f, 0, SEEK_END) != 0) return -1;
    return _ftelli64(f);
#else
    if (fseeko(f, 0, SEEK_END) != 0) return -1;
    return static_cast<long long>(ftello(f));
#endif
}

struct FileCloser {
    std::FILE* f;
    ~FileCloser() { if (f) std::fclose(f); }
};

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

    detail::FileCloser file{std::fopen(path.c_str(), "rb")};
    std::FILE* f = file.f;
    if (!f) return fail(error, "cannot open '" + path + "': " + std::strerror(errno));
    const long long end = detail::size64(f);
    if (end < 0) return fail(error, "cannot find out the size of '" + path + "'");
    const uint64_t fsize = static_cast<uint64_t>(end);
    if (fsize < 44) return fail(error, "'" + path + "' is too short to be a WAV file");
    if (fsize > detail::kMaxRiffBytes)
        return fail(error, "'" + path + "' is larger than 4 GB, more than a WAV file can "
                           "describe (RF64 is not read); split it");

    // Reads n bytes at `at`; only what is needed is ever held in memory.
    auto readAt = [f](uint64_t at, void* dst, size_t n) {
        return detail::seek64(f, at) && std::fread(dst, 1, n, f) == n;
    };
    const std::string read_error = "cannot read all of '" + path + "'";

    uint8_t riff[12];
    if (!readAt(0, riff, sizeof(riff))) return fail(error, read_error);
    if (std::memcmp(riff, "RIFF", 4) != 0 || std::memcmp(riff + 8, "WAVE", 4) != 0)
        return fail(error, "'" + path + "' is not a RIFF/WAVE file");

    uint64_t pos = 12;
    bool fmt_seen = false;
    uint16_t fmt_code = 0;      // wFormatTag as written in the file
    uint16_t eff_code = 0;      // effective tag (unwrapped from EXTENSIBLE)
    uint64_t data_off = 0, data_len = 0;
    uint32_t data_declared = 0;
    info.declared_frames = 0;
    while (pos + 8 <= fsize) {
        // The chunk header and, for 'fmt ', as far as the SubFormat tag.
        uint8_t ck[34] = {};
        const size_t have = static_cast<size_t>(std::min<uint64_t>(sizeof(ck), fsize - pos));
        if (!readAt(pos, ck, have)) return fail(error, read_error);
        const uint32_t cklen = le32(ck + 4);
        if (std::memcmp(ck, "fmt ", 4) == 0) {
            // Need at least 24 bytes from `pos` to read through the
            // bits-per-sample field; bail on a truncated fmt chunk.
            if (have < 24)
                return fail(error, "truncated 'fmt ' chunk in '" + path + "'");
            fmt_code      = le16(ck + 8);
            info.channels = le16(ck + 10);
            info.sample_rate = le32(ck + 12);
            info.bits     = le16(ck + 22);
            eff_code      = fmt_code;
            if (fmt_code == 0xFFFEu) {
                // WAVE_FORMAT_EXTENSIBLE: cbSize (2B) then
                // wValidBitsPerSample (2B), dwChannelMask (4B) and a
                // 16-byte SubFormat GUID whose leading uint16 is the plain
                // format tag. That places the tag at fmt-data offset 24,
                // i.e. `pos + 32`.
                const uint16_t cb_size = have >= 26 ? le16(ck + 24) : 0;
                if (cklen < 40 || cb_size < 22 || have < 34)
                    return fail(error,
                        "'" + path + "' declares WAVE_FORMAT_EXTENSIBLE but "
                        "its 'fmt ' chunk has no SubFormat GUID");
                eff_code = le16(ck + 32);
                info.extensible = true;
            }
            info.is_float = (eff_code == 3);
            fmt_seen = true;
        } else if (std::memcmp(ck, "data", 4) == 0) {
            data_off = pos + 8;
            data_declared = cklen;
            // CRITICAL: clamp the chunk-declared length to what the file
            // actually contains. A malformed/truncated WAV can declare a
            // huge `data` length.
            data_len = std::min<uint64_t>(cklen, fsize - data_off);
            break;
        }
        // Advance by the chunk; RIFF chunks are WORD-aligned, so an
        // odd-sized chunk is followed by one pad byte (legal WAVs with an
        // odd-length LIST/bext chunk before `data` misparsed without it).
        pos += 8ull + cklen + (cklen & 1u);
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

    const uint64_t frame_bytes =
        static_cast<uint64_t>(bytes_per_sample) * std::max<uint16_t>(1, info.channels);
    if (data_declared != 0xFFFFFFFFu)
        info.declared_frames = static_cast<uint32_t>(data_declared / frame_bytes);

    const uint64_t total = data_len / bytes_per_sample;
    const std::string too_large = "'" + path + "' is too large to load into memory (" +
        std::to_string(data_len >> 20) + " MB of audio); use a shorter file";
    if (total > static_cast<uint64_t>(SIZE_MAX / sizeof(float))) return fail(error, too_large);
    const size_t total_samples = static_cast<size_t>(total);
    info.num_frames = static_cast<uint32_t>(
        total_samples / std::max<uint16_t>(1, info.channels));
    std::vector<uint8_t> block;
    try {
        out.resize(total_samples);
        block.resize((size_t(1) << 16) * bytes_per_sample);
    } catch (const std::bad_alloc&) {
        return fail(error, too_large);
    }

    // Sample bytes are copied, never aliased.
    if (!detail::seek64(f, data_off)) return fail(error, read_error);
    for (size_t done = 0; done < total_samples;) {
        const size_t n = std::min(size_t(1) << 16, total_samples - done);
        if (std::fread(block.data(), bytes_per_sample, n, f) != n)
            return fail(error, read_error);
        const uint8_t* src = block.data();
        float* dst = out.data() + done;
        if (eff_code == 1 && info.bits == 16) {
            const float scale = 1.0f / 32768.0f;
            for (size_t i = 0; i < n; ++i) {
                int16_t v;
                std::memcpy(&v, src + i * 2, sizeof(v));
                dst[i] = static_cast<float>(v) * scale;
            }
        } else if (eff_code == 1 && info.bits == 24) {
            const float scale = 1.0f / 8388608.0f;   // 2^23
            for (size_t i = 0; i < n; ++i)
                dst[i] = static_cast<float>(detail::s24(src + i * 3)) * scale;
        } else if (eff_code == 1 && info.bits == 32) {
            const float scale = 1.0f / 2147483648.0f;   // 2^31
            for (size_t i = 0; i < n; ++i) {
                int32_t v;
                std::memcpy(&v, src + i * 4, sizeof(v));
                dst[i] = static_cast<float>(v) * scale;
            }
        } else {   // eff_code == 3, 32-bit float
            std::memcpy(dst, src, n * sizeof(float));
        }
        done += n;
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

    // The RIFF size is 36 + the data bytes, in 32 bits.
    if (num_samples > (0xFFFFFFFFull - 36ull) / sizeof(int16_t))
        return fail(error, "the audio is too long for a WAV file (more than 4 GB); "
                           "'" + path + "' was not written");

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
    if (!f) return fail(error, "cannot create '" + path + "': " + std::strerror(errno));

    auto abort_write = [&](const char* what) {
        std::fclose(f);
        std::remove(path.c_str());
        return fail(error, std::string(what) + " while writing '" + path + "'");
    };

    if (std::fwrite(hdr.data(), 1, hdr.size(), f) != hdr.size())
        return abort_write("short write of the WAV header");

    int16_t i16[4096];
    for (size_t done = 0; done < num_samples;) {
        const size_t n = std::min<size_t>(4096, num_samples - done);
        for (size_t i = 0; i < n; ++i) {
            float v = std::max(-1.f, std::min(1.f, pcm[done + i]));
            i16[i] = static_cast<int16_t>(v * 32767.f);
        }
        if (std::fwrite(i16, sizeof(int16_t), n, f) != n)
            return abort_write("short write of the sample data");
        done += n;
    }

    if (std::fclose(f) != 0) {
        std::remove(path.c_str());
        return fail(error, "close failed (data may not have reached the disk) "
                           "for '" + path + "'");
    }
    return true;
}

} // namespace wav
} // namespace gw
