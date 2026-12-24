/**
 * @file iq_io.hpp
 * @brief IQ recording and playback to/from interleaved float WAV files.
 *
 * Records the post-downconvert complex baseband as a 2-channel float32 WAV:
 *   channel 0 = I (real part)
 *   channel 1 = Q (imag part)
 *
 * This format is widely interoperable: GNU Radio, Inspectrum, SDR# etc. all
 * understand 2-channel float WAV as IQ. Header is the standard RIFF/WAVE.
 *
 * Use IQRecorder to dump the receive baseband for offline analysis.
 * Use IQPlayer to replay a recorded WAV as if it were live RX (drives the
 * loopback ring or a custom callback).
 */
#pragma once

#include "types.hpp"
#include <cerrno>
#include <cstdio>
#include <cstdint>
#include <algorithm>
#include <cstring>
#include <string>
#include <vector>
#include <mutex>
#include <new>

namespace gw {

class IQRecorder {
public:
    /** The most frames one WAV header can state: the RIFF size field is 36 + data bytes in 32 bits. */
    static constexpr uint64_t kMaxFrames = (0xFFFFFFFFull - 36ull) / (2u * sizeof(float));

    IQRecorder() = default;
    ~IQRecorder() { close(); }

    /** Open a WAV file for writing. Returns true on success.
     *  @param path        File path
     *  @param sample_rate Audio sample rate (Hz)  */
    bool open(const std::string& path, uint32_t sample_rate) {
        std::lock_guard<std::mutex> lk(mtx_);
        close_locked();
        f_ = std::fopen(path.c_str(), "wb");
        if (!f_) return false;
        write_failed_ = false;
        sample_rate_ = sample_rate;
        // Write a placeholder header; we'll patch sizes on close.
        path_ = path;
        writeHeader(0);
        if (write_failed_) {
            std::fclose(f_);
            f_ = nullptr;
            path_.clear();
            return false;
        }
        return true;
    }

    /** Append a chunk of complex baseband samples. */
    void write(const ComplexSample* samples, size_t n) {
        std::lock_guard<std::mutex> lk(mtx_);
        // After a failed write the file ends at the last whole chunk that was
        // counted; appending more would put data past a short write, out of
        // I/Q alignment with the size the header will declare.
        if (!f_ || n == 0 || write_failed_) return;
        // Interleave I/Q into a temporary buffer
        std::vector<float> buf(2 * n);
        for (size_t i = 0; i < n; ++i) {
            buf[2*i + 0] = samples[i].real();
            buf[2*i + 1] = samples[i].imag();
        }
        if (std::fwrite(buf.data(), sizeof(float), buf.size(), f_)
                != buf.size()) {
            // Disk full, share dropped, quota hit: latch it so isOpen()
            // stops claiming the recording is healthy.
            write_failed_ = true;
            return;
        }
        frame_count_ += n;
    }

    /** Close the file, patching the RIFF/data sizes in the header. False when the open file could
     *  not be completed (true when none was open). */
    bool close() {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!f_) return true;
        close_locked();
        return !write_failed_;
    }

    /** True only while the file is open AND every write so far succeeded. */
    bool isOpen() const {
        std::lock_guard<std::mutex> lk(mtx_);
        return f_ != nullptr && !write_failed_;
    }

    /** True once any header or payload write has failed. Latched until the
     *  next open(). */
    bool writeFailed() const {
        std::lock_guard<std::mutex> lk(mtx_);
        return write_failed_;
    }

    uint64_t frameCount() const {
        std::lock_guard<std::mutex> lk(mtx_);
        return frame_count_;
    }

private:
    /** Write one field, latching any short write. */
    void put(const void* p, size_t sz) {
        if (!f_ || write_failed_) return;
        if (std::fwrite(p, 1, sz, f_) != sz) write_failed_ = true;
    }

    void writeHeader(uint32_t data_bytes) {
        if (!f_) return;
        const uint16_t channels = 2;
        const uint16_t bits     = 32;
        const uint16_t fmt_code = 3;   // IEEE float
        const uint32_t byte_rate = sample_rate_ * channels * (bits / 8);
        const uint16_t block_align = channels * (bits / 8);

        if (std::fseek(f_, 0, SEEK_SET) != 0) { write_failed_ = true; return; }
        // data_bytes is capped in close_locked() so this cannot wrap.
        const uint32_t riff_size = 36u + data_bytes;
        uint32_t fmt_size  = 16;
        put("RIFF", 4);
        put(&riff_size, 4);
        put("WAVEfmt ", 8);
        put(&fmt_size, 4);
        put(&fmt_code, 2);
        put(&channels, 2);
        put(&sample_rate_, 4);
        put(&byte_rate, 4);
        put(&block_align, 2);
        put(&bits, 2);
        put("data", 4);
        put(&data_bytes, 4);
    }

    void close_locked() {
        if (!f_) return;
        // Patch sizes. A canonical RIFF size field is 32 bits, so a capture
        // past 4 GiB of payload (about 3.1 hours of 48 kHz stereo float)
        // cannot be described by this header: clamp to a whole number of
        // I/Q frames and say so rather than writing a wrapped size that
        // readers would silently mis-truncate. RF64/W64 would be the real
        // answer for captures that long.
        // The RIFF size field is 36 + data bytes, so the largest payload a
        // canonical header can describe is 0xFFFFFFFF - 36, rounded down to
        // whole I/Q frames (8 bytes): 0xFFFFFFD8.
        constexpr uint64_t kMaxDataBytes = kMaxFrames * 2u * sizeof(float);
        const uint64_t want_bytes = frame_count_ * 2u * sizeof(float);
        uint32_t data_bytes;
        bool clamped = false;
        if (want_bytes > kMaxDataBytes) {
            data_bytes = static_cast<uint32_t>(kMaxDataBytes);
            clamped = true;
            std::fprintf(stderr,
                "[iq_io] capture of %llu payload bytes exceeds the 32-bit "
                "WAV size field; header clamped to %u bytes and the tail of "
                "'%s' will not be readable\n",
                static_cast<unsigned long long>(want_bytes), data_bytes,
                path_.c_str());
        } else {
            data_bytes = static_cast<uint32_t>(want_bytes);
        }
        // Patch the header even after a failed write: the frames counted so
        // far are on disk and rewriting 44 bytes in place normally succeeds
        // on a full disk. put() skips every write while write_failed_ is set,
        // so clear it for the patch and restore it afterwards.
        const bool failed_before = write_failed_;
        write_failed_ = false;
        writeHeader(data_bytes);
        write_failed_ = failed_before || write_failed_ || clamped;
        if (std::fclose(f_) != 0) {
            // The final flush failed (disk full, removed media): the file on
            // disk is incomplete even though every fwrite was accepted.
            std::fprintf(stderr, "[iq_io] closing '%s' failed; the capture "
                         "is incomplete\n", path_.c_str());
            write_failed_ = true;
        }
        f_ = nullptr;
        path_.clear();
        frame_count_ = 0;
    }

    mutable std::mutex mtx_;
    std::FILE* f_       = nullptr;
    uint32_t   sample_rate_ = 48000;
    std::string path_;
    uint64_t   frame_count_ = 0;
    bool       write_failed_ = false;
};

class IQPlayer {
public:
    /** Read an entire IQ WAV into memory. Returns false on error, and then
     *  `error`, when given, receives a sentence naming the reason; the player
     *  keeps what it held before.
     *
     *  Walks the RIFF chunk list rather than assuming the canonical 44-byte
     *  header: a standards-conformant IEEE-float WAV may carry an 18- or
     *  40-byte fmt chunk and a 'fact' chunk before 'data' (SoX and GNU Radio
     *  both write these), and reading the size field at a fixed offset then
     *  hands header bytes to the demodulator as if they were I/Q. The
     *  declared payload size is also clamped to the bytes the file actually
     *  contains, so a hostile or truncated header cannot drive a multi-GiB
     *  allocation out of a function contracted to return false. */
    bool open(const std::string& path, std::string* error = nullptr) {
        if (error) error->clear();
        auto say = [&](const std::string& why) {
            if (error) *error = why;
            return false;
        };
        FILE* f = std::fopen(path.c_str(), "rb");
        if (!f) return say("cannot open '" + path + "': " + std::strerror(errno));

        const std::string not_wav = "'" + path + "' is not a WAV file";
        const std::string unreadable = "cannot read all of '" + path + "'";
        auto fail = [&](const std::string& why) { std::fclose(f); return say(why); };

        uint8_t riff[12];
        if (std::fread(riff, 1, 12, f) != 12) return fail(not_wav);
        if (std::memcmp(riff, "RIFF", 4) != 0 ||
            std::memcmp(riff + 8, "WAVE", 4) != 0) return fail(not_wav);

        // Real file length, so a declared size can be bounded against it.
        const long long file_end = size64(f);
        if (file_end < 12) return fail(unreadable);
        const uint64_t file_size = static_cast<uint64_t>(file_end);
        if (!seek64(f, 12)) return fail(unreadable);

        auto rdU16 = [](const uint8_t* p) -> uint16_t {
            return static_cast<uint16_t>(p[0] | (p[1] << 8));
        };
        auto rdU32 = [](const uint8_t* p) -> uint32_t {
            return static_cast<uint32_t>(p[0]) |
                   (static_cast<uint32_t>(p[1]) << 8) |
                   (static_cast<uint32_t>(p[2]) << 16) |
                   (static_cast<uint32_t>(p[3]) << 24);
        };

        bool     have_fmt   = false;
        uint16_t fmt_code   = 0;
        uint16_t channels   = 0;
        uint16_t bits       = 0;
        uint32_t sr         = 0;
        uint64_t data_off   = 0;
        uint64_t data_bytes = 0;
        bool     have_data  = false;

        uint64_t pos = 12;
        while (pos + 8 <= file_size) {
            uint8_t ch[8];
            if (!seek64(f, pos)) return fail(unreadable);
            if (std::fread(ch, 1, 8, f) != 8) break;
            const uint32_t declared = rdU32(ch + 4);
            const uint64_t body     = pos + 8;
            // Clamp to what the file really holds; a chunk header may lie.
            const uint64_t avail    = (body < file_size) ? (file_size - body) : 0;
            const uint64_t size     = std::min<uint64_t>(declared, avail);

            if (std::memcmp(ch, "fmt ", 4) == 0 && size >= 16) {
                uint8_t fmt[40] = {};
                const size_t want = static_cast<size_t>(std::min<uint64_t>(size, 40));
                if (std::fread(fmt, 1, want, f) != want) return fail(unreadable);
                fmt_code = rdU16(fmt + 0);
                channels = rdU16(fmt + 2);
                sr       = rdU32(fmt + 4);
                bits     = rdU16(fmt + 14);
                // WAVE_FORMAT_EXTENSIBLE: the real codec is the first two
                // bytes of the 16-byte SubFormat GUID at offset 24.
                if (fmt_code == 0xFFFE && want >= 26) {
                    fmt_code = rdU16(fmt + 24);
                }
                have_fmt = true;
            } else if (std::memcmp(ch, "data", 4) == 0) {
                data_off   = body;
                data_bytes = size;
                have_data  = true;
            }
            if (have_fmt && have_data) break;
            // Chunks are word-aligned: an odd size is followed by a pad byte.
            pos = body + size + (size & 1u);
            if (size == 0 && declared != 0) break;   // unusable / truncated
            if (declared == 0 && std::memcmp(ch, "data", 4) == 0) break;
        }

        if (!have_fmt || !have_data)
            return fail("'" + path + "' has no 'fmt ' chunk or no 'data' chunk");
        // We only support 2-channel IEEE float32 (fmt code 3).
        if (fmt_code != 3 || channels != 2 || bits != 32)
            return fail("'" + path + "' is not an I/Q recording: it needs 2 channels "
                        "of 32-bit float");

        // Read straight into the samples: a std::complex<float> is laid out as
        // two floats, I then Q. A trailing odd float is dropped.
        const uint64_t want = data_bytes / sizeof(ComplexSample);
        const std::string too_large = "'" + path + "' is too large to load into memory (" +
            std::to_string(data_bytes >> 20) + " MB); use a shorter recording";
        std::vector<ComplexSample> in;
        if (want > static_cast<uint64_t>(SIZE_MAX / sizeof(ComplexSample)))
            return fail(too_large);
        try {
            in.resize(static_cast<size_t>(want));
        } catch (const std::bad_alloc&) {
            return fail(too_large);
        }
        if (!seek64(f, data_off)) return fail(unreadable);
        // Trust the count actually read, so a file that shrank cannot leave
        // zero samples at the end.
        const size_t got = in.empty()
            ? 0 : std::fread(in.data(), sizeof(ComplexSample), in.size(), f);
        std::fclose(f);
        in.resize(got);

        // A header that describes a payload the file does not contain is a
        // failed load, not an empty stream: report it instead of handing
        // back a player that is silently already at its end.
        if (in.empty()) return say("'" + path + "' holds no samples");

        samples_.swap(in);
        sample_rate_ = sr ? sr : 48000u;
        pos_ = 0;
        return true;
    }

    /** Read up to n complex samples into out. Returns count read. */
    size_t read(ComplexSample* out, size_t n) {
        if (pos_ >= samples_.size()) return 0;
        size_t k = std::min(n, samples_.size() - pos_);
        for (size_t i = 0; i < k; ++i) out[i] = samples_[pos_ + i];
        pos_ += k;
        return k;
    }

    void rewind() { pos_ = 0; }
    bool atEnd() const { return pos_ >= samples_.size(); }
    uint32_t sampleRate() const { return sample_rate_; }
    size_t   total() const { return samples_.size(); }

private:
    /// 64-bit offsets: Windows' `long`, and so std::ftell, stops at 2 GiB.
    static bool seek64(std::FILE* f, uint64_t pos) {
#ifdef _WIN32
        return _fseeki64(f, static_cast<long long>(pos), SEEK_SET) == 0;
#else
        return fseeko(f, static_cast<off_t>(pos), SEEK_SET) == 0;
#endif
    }
    static long long size64(std::FILE* f) {
#ifdef _WIN32
        if (_fseeki64(f, 0, SEEK_END) != 0) return -1;
        return _ftelli64(f);
#else
        if (fseeko(f, 0, SEEK_END) != 0) return -1;
        return static_cast<long long>(ftello(f));
#endif
    }

    std::vector<ComplexSample> samples_;
    uint32_t sample_rate_ = 48000;
    size_t   pos_         = 0;
};

} // namespace gw
