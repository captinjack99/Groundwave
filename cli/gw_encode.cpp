/**
 * @file gw_encode.cpp
 * @brief CLI: WAV audio → Groundwave real passband file (float32).
 *
 * Reads a WAV input, encodes via Opus → frame builder → LDPC → interleaver
 * → symbol mapper → OFDM modulator → IQ upconverter, and writes the
 * resulting real passband float32 samples to a `.raw` file: the
 * synchronisation preamble first, then one LDPC codeword per Opus frame.
 *
 * Usage:
 *   gw_encode -i input.wav -o output.raw [options]
 *
 * Options:
 *   -m <bpsk|qpsk|qam16|qam64|qam256|qam1024|qam4096>
 *   -f <fec rate, e.g. 1/2, 3/4>
 *   -F <fft_size>
 *   -s <sample_rate>
 *   -b <opus bitrate bps>
 *   -c <center freq Hz>
 *   --headless  : do not print progress
 */
#include "wav_io.hpp"
#include <algorithm>
#include "types.hpp"
#include "ofdm.hpp"
#include "frame.hpp"
#include "ldpc.hpp"
#include "interleaver.hpp"
#include "opus_codec.hpp"
#include "iq_converter.hpp"
#include "snr_calculator.hpp"   // modulationName / fecRateName

#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>
#include <cstdlib>

using namespace gw;

namespace {

void usage() {
    std::fprintf(stderr,
        "gw_encode -i in.wav -o out.raw [-m mod] [-f rate] [-F fft] [-s sr] [-b bps] [-c freq] [--headless]\n"
        "  -m: bpsk|qpsk|qam16|qam64|qam256|qam1024|qam4096 (default: qpsk)\n"
        "  -f: 1/4 1/3 2/5 1/2 3/5 2/3 3/4 4/5 5/6 8/9 9/10 (default: 1/2)\n"
        "  -F: fft size, power of two (default: 256)\n"
        "  -s: sample rate Hz (default: 48000)\n"
        "  -b: opus bitrate bps (default: 24000)\n"
        "  -c: center frequency Hz for IQ upconvert (default: 12000)\n"
        "  --headless: suppress progress output on stderr (errors still print)\n"
        "Input WAV: PCM 16/24/32-bit or IEEE float 32-bit, plain or\n"
        "WAVE_FORMAT_EXTENSIBLE, at an Opus rate (8/12/16/24/48 kHz), 1-2 ch.\n");
}

Modulation parseMod(const std::string& s, bool& ok) {
    ok = true;
    if (s == "bpsk") return Modulation::BPSK;
    if (s == "qpsk") return Modulation::QPSK;
    if (s == "qam16") return Modulation::QAM16;
    if (s == "qam64") return Modulation::QAM64;
    if (s == "qam256") return Modulation::QAM256;
    if (s == "qam1024") return Modulation::QAM1024;
    if (s == "qam4096") return Modulation::QAM4096;
    ok = false;
    return Modulation::QPSK;
}

FECRate parseFec(const std::string& s, bool& ok) {
    ok = true;
    if (s == "1/4")  return FECRate::Rate_1_4;
    if (s == "1/3")  return FECRate::Rate_1_3;
    if (s == "2/5")  return FECRate::Rate_2_5;
    if (s == "1/2")  return FECRate::Rate_1_2;
    if (s == "3/5")  return FECRate::Rate_3_5;
    if (s == "2/3")  return FECRate::Rate_2_3;
    if (s == "3/4")  return FECRate::Rate_3_4;
    if (s == "4/5")  return FECRate::Rate_4_5;
    if (s == "5/6")  return FECRate::Rate_5_6;
    if (s == "8/9")  return FECRate::Rate_8_9;
    if (s == "9/10") return FECRate::Rate_9_10;
    ok = false;
    return FECRate::Rate_1_2;
}

/// Strict integer option parsing: "-F abc" must be an error, not FFT size 0.
bool parseU32(const std::string& s, uint32_t& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    const unsigned long v = std::strtoul(s.c_str(), &end, 10);
    if (end == s.c_str() || *end != '\0') return false;
    if (v > 0xFFFFFFFFul) return false;
    out = static_cast<uint32_t>(v);
    return true;
}

bool parseFloat(const std::string& s, float& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0') return false;
    out = static_cast<float>(v);
    return true;
}

inline bool isPow2InRange(uint32_t n) {
    return n >= 64 && n <= 16384 && (n & (n - 1)) == 0;
}
inline bool isOpusRate(uint32_t r) {
    return r == 8000 || r == 12000 || r == 16000 || r == 24000 || r == 48000;
}

} // anonymous

static int run(int argc, char** argv) {
    std::string in_path, out_path;
    Modulation mod = Modulation::QPSK;
    FECRate    fec = FECRate::Rate_1_2;
    uint32_t   fft_size = 256;
    uint32_t   sample_rate = 48000;
    uint32_t   opus_bps = 24000;
    float      center_hz = 12000.f;
    bool       headless = false;

    // Every token must be recognised and every value-taking option must have
    // its value: silently ignoring "-M qam16" encoded at the default QPSK and
    // exited 0, and the matching gw_decode then failed every frame with no
    // way to tell which side was misconfigured.
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") { usage(); return 0; }
        if (a == "--headless") { headless = true; continue; }

        const bool takes_value =
            (a == "-i" || a == "-o" || a == "-m" || a == "-f" ||
             a == "-F" || a == "-s" || a == "-b" || a == "-c");
        if (!takes_value) {
            std::fprintf(stderr, "Error: unknown option '%s'.\n", a.c_str());
            usage();
            return 1;
        }
        if (i + 1 >= argc) {
            std::fprintf(stderr, "Error: option '%s' requires a value.\n", a.c_str());
            usage();
            return 1;
        }
        const std::string v = argv[++i];
        bool ok = true;
        if      (a == "-i") in_path = v;
        else if (a == "-o") out_path = v;
        else if (a == "-m") {
            mod = parseMod(v, ok);
            if (!ok) { std::fprintf(stderr, "Error: unknown modulation '%s'\n", v.c_str()); return 1; }
        }
        else if (a == "-f") {
            fec = parseFec(v, ok);
            if (!ok) { std::fprintf(stderr, "Error: unknown FEC rate '%s'\n", v.c_str()); return 1; }
        }
        else if (a == "-F") ok = parseU32(v, fft_size);
        else if (a == "-s") ok = parseU32(v, sample_rate);
        else if (a == "-b") ok = parseU32(v, opus_bps);
        else if (a == "-c") ok = parseFloat(v, center_hz);
        if (!ok) {
            std::fprintf(stderr, "Error: '%s' is not a valid value for %s.\n",
                         v.c_str(), a.c_str());
            return 1;
        }
    }
    if (in_path.empty() || out_path.empty()) { usage(); return 1; }

    // Validate numeric args BEFORE constructing the DSP objects, which
    // throw on invalid input (uncaught → std::terminate). Fail cleanly.
    if (!isPow2InRange(fft_size)) {
        std::fprintf(stderr, "Error: FFT size %u must be a power of two in [64, 16384].\n",
                     fft_size);
        return 1;
    }
    if (sample_rate < 8000 || sample_rate > 768000) {
        std::fprintf(stderr, "Error: sample rate %u Hz out of range [8000, 768000].\n",
                     sample_rate);
        return 1;
    }
    if (opus_bps < 6000 || opus_bps > 510000) {
        std::fprintf(stderr, "Error: opus bitrate %u out of range [6000, 510000].\n",
                     opus_bps);
        return 1;
    }
    // Center frequency must sit inside (0, Nyquist) — the IQUpconverter
    // ctor throws otherwise (uncaught → terminate, no message).
    const float nyquist = static_cast<float>(sample_rate) / 2.f;
    if (!(center_hz > 0.f && center_hz < nyquist)) {
        std::fprintf(stderr, "Error: center freq %.0f Hz must be inside "
                     "(0, %.0f) at this sample rate.\n",
                     static_cast<double>(center_hz),
                     static_cast<double>(nyquist));
        return 1;
    }

    // Read WAV
    std::vector<float> pcm;
    wav::WavInfo info{};
    std::string wav_err;
    if (!wav::readFloat(in_path, pcm, info, &wav_err)) {
        std::fprintf(stderr, "Failed to read WAV: %s\n", wav_err.c_str());
        return 2;
    }
    if (!headless) {
        std::fprintf(stderr, "Input: %u Hz, %u channels, %u frames, %u-bit %s%s\n",
                     info.sample_rate, info.channels, info.num_frames, info.bits,
                     info.is_float ? "float" : "PCM",
                     info.extensible ? " (extensible)" : "");
    }

    // Opus only supports a fixed set of sample rates and 1-2 channels;
    // the OpusAudioEncoder ctor THROWS otherwise (uncaught → terminate).
    if (!isOpusRate(info.sample_rate)) {
        std::fprintf(stderr,
            "Error: input sample rate %u Hz is not supported by Opus "
            "(need 8000/12000/16000/24000/48000). Resample the WAV first.\n",
            info.sample_rate);
        return 2;
    }
    if (info.channels < 1 || info.channels > 2) {
        std::fprintf(stderr, "Error: input has %u channels; Opus needs 1 or 2.\n",
                     info.channels);
        return 2;
    }

    // Set up Opus
    OpusConfig oc;
    oc.sample_rate = info.sample_rate;
    oc.channels    = static_cast<uint8_t>(info.channels);
    oc.bitrate     = opus_bps;
    oc.frame_ms    = 20.f;
    // One Opus packet per LDPC frame, and the frame is a fixed-size
    // container. Unconstrained VBR peaks well past the nominal bitrate
    // (a 24 kbps stereo frame measured 121 bytes against a 60-byte
    // average), which no fixed capacity can absorb; the encoder therefore
    // runs CBR so the packet size the capacity check computes is the packet
    // size the encoder actually produces.
    oc.vbr         = false;
    // A WAV/tone payload is music, not speech: inband FEC (LBRR) exists
    // only on the SILK path, so asking for it on a music stream produces
    // nothing but a warning. Say what the stream is and turn the
    // protection that cannot apply off.
    oc.content     = OpusContentType::Music;
    oc.inband_fec  = false;
    OpusAudioEncoder enc(oc);
    const size_t opus_frame_samples = oc.frameSamplesTotal();

    // Set up modem chain. target_bw_hz keeps the active subcarriers inside
    // the passband around center_hz (same derivation as gw_decode, so the
    // two tools' allocations agree by default).
    OFDMParams ofdm;
    ofdm.fft_size    = static_cast<uint16_t>(fft_size);
    ofdm.modulation  = mod;
    ofdm.sample_rate = sample_rate;
    ofdm.target_bw_hz = 2.f * 0.8f * std::min(center_hz, nyquist - center_hz);
    OFDMModulator mod_engine(ofdm);

    LDPCEncoder ldpc(fec, LDPCBlockSize::Short);
    BitInterleaver inter(ldpc.codewordBits());

    // The FrameBuilder capacity is the PAYLOAD size — build() wraps it in
    // FRAME_OVERHEAD (sync + header + CRC) more bytes, so the built frame is
    // exactly payloadBytes() long and the decoder's FrameParser sees the CRC
    // where the builder put it. payloadBytes() is floor(k/8): infoBytes()
    // rounds UP, and at every rate whose k is not a multiple of 8 that last
    // byte is only partly systematic, so using it as a capacity corrupts the
    // final payload byte and fails the CRC.
    const size_t payload_cap =
        ldpc.payloadBytes() > constants::FRAME_OVERHEAD
            ? ldpc.payloadBytes() - constants::FRAME_OVERHEAD : 0;

    // A packet costs PACKET_HEADER_BYTES + its own length. Refuse the run up
    // front when the configured Opus bitrate cannot fit, instead of emitting
    // CRC-correct but EMPTY frames and exiting 0 — FrameBuilder::addPacket
    // returns false in that case and build() still produces a valid frame.
    const size_t nominal_opus_bytes = static_cast<size_t>(
        (static_cast<double>(opus_bps) * (oc.frame_ms / 1000.0)) / 8.0 + 0.5);
    if (payload_cap < nominal_opus_bytes + PACKET_HEADER_BYTES) {
        std::fprintf(stderr,
            "Error: Opus at %u bps needs about %zu bytes per %.0f ms frame "
            "(%zu with the packet header) but the LDPC payload at %s %s holds "
            "only %zu bytes per frame.\n"
            "       Lower -b, or pick a weaker-protection -f (higher rate).\n",
            opus_bps, nominal_opus_bytes, static_cast<double>(oc.frame_ms),
            nominal_opus_bytes + PACKET_HEADER_BYTES,
            modulationName(mod), fecRateName(fec), payload_cap);
        return 1;
    }

    // Up-convert real passband at center_hz
    IQUpconverter upconv(sample_rate, center_hz);

    FILE* fout = std::fopen(out_path.c_str(), "wb");
    if (!fout) { std::fprintf(stderr, "Cannot open %s\n", out_path.c_str()); return 3; }

    // Abandon the run, leaving no truncated .raw behind for a script to
    // mistake for a good encode.
    auto abort_run = [&](int code) {
        std::fclose(fout);
        std::remove(out_path.c_str());
        return code;
    };

    // The stream opens with the synchronisation preamble, exactly as on air:
    // gw_decode acquires timing on it and takes its channel and noise
    // estimates from it. Without one the decoder could only assume a flat
    // channel and a window at a guessed offset: before the preamble was
    // added, 64-QAM 5/6 decoded but 256-QAM and 1024-QAM 5/6 failed every
    // frame of a clean file.
    {
        std::vector<float> pre_passband;
        upconv.upconvert(mod_engine.generatePreamble(), pre_passband);
        if (std::fwrite(pre_passband.data(), sizeof(float), pre_passband.size(),
                        fout) != pre_passband.size()) {
            std::fprintf(stderr, "Error: short write to %s (disk full or "
                         "device removed?)\n", out_path.c_str());
            return abort_run(5);
        }
    }

    uint32_t frame_no = 0;
    bool io_error = false;
    bool capacity_error = false;
    bool opus_error = false;
    size_t last_packet_bytes = 0;

    // Encode one Opus frame worth of PCM (already zero-padded to a whole
    // frame by the caller) and write its passband samples.
    auto encode_one = [&](const float* samples) -> bool {
        std::vector<uint8_t> opus_packet;
        if (!enc.encode(samples, opus_packet)) {
            opus_error = true;
            return false;
        }
        last_packet_bytes = opus_packet.size();

        FrameBuilder fb(payload_cap);
        if (!fb.addPacket(0, opus_packet.data(), opus_packet.size())) {
            capacity_error = true;
            return false;
        }
        ByteVec raw = fb.build(frame_no++, fec, mod);
        // The LDPC info block is infoBytes() = ceil(k/8); the frame occupies
        // the first payloadBytes() of it and the (at most one) remaining byte
        // is padding the receiver never parses.
        raw.resize(ldpc.infoBytes(), 0);

        std::vector<uint8_t> codeword(ldpc.codewordBytes(), 0);
        ldpc.encode(raw.data(), codeword.data());

        std::vector<uint8_t> interleaved(ldpc.codewordBytes(), 0);
        inter.interleave(codeword.data(), interleaved.data());

        // OFDM modulate
        ComplexBuf bb;
        mod_engine.modulateBits(interleaved.data(), ldpc.codewordBits(), bb);

        // IQ upconvert to passband
        std::vector<float> passband;
        upconv.upconvert(bb, passband);
        if (std::fwrite(passband.data(), sizeof(float), passband.size(), fout)
            != passband.size()) {
            io_error = true;
            return false;
        }
        return true;
    };

    size_t pcm_pos = 0;
    while (pcm_pos + opus_frame_samples <= pcm.size()) {
        if (!encode_one(pcm.data() + pcm_pos)) break;
        pcm_pos += opus_frame_samples;
    }

    // Trailing partial frame: zero-pad the remainder into a whole Opus frame
    // rather than dropping up to one frame duration of audio off the end of
    // every clip whose length is not a multiple of the frame.
    size_t padded_samples = 0;
    if (!io_error && !capacity_error && !opus_error && pcm_pos < pcm.size()) {
        std::vector<float> tail(opus_frame_samples, 0.f);
        const size_t remain = pcm.size() - pcm_pos;
        std::copy(pcm.begin() + static_cast<ptrdiff_t>(pcm_pos), pcm.end(),
                  tail.begin());
        padded_samples = opus_frame_samples - remain;
        if (encode_one(tail.data())) pcm_pos = pcm.size();
    }

    if (opus_error) {
        std::fprintf(stderr, "Error: Opus encode failed at frame %u.\n", frame_no);
        return abort_run(4);
    }
    if (capacity_error) {
        std::fprintf(stderr,
            "Error: Opus packet of %zu bytes (+%zu header) does not fit the "
            "%zu-byte LDPC payload at %s %s.\n"
            "       Lower -b, or pick a weaker-protection -f (higher rate).\n",
            last_packet_bytes, PACKET_HEADER_BYTES, payload_cap,
            modulationName(mod), fecRateName(fec));
        return abort_run(4);
    }
    if (io_error) {
        std::fprintf(stderr, "Error: short write to %s (disk full or device "
                     "removed?)\n", out_path.c_str());
        return abort_run(5);
    }
    if (std::fclose(fout) != 0) {
        std::fprintf(stderr, "Error: closing %s failed; the output may be "
                     "incomplete.\n", out_path.c_str());
        std::remove(out_path.c_str());
        return 5;
    }
    if (frame_no == 0) {
        std::fprintf(stderr, "Error: input holds no audio to encode.\n");
        std::remove(out_path.c_str());
        return 2;
    }
    if (!headless) {
        std::fprintf(stderr, "Encoded %u frames -> %s", frame_no, out_path.c_str());
        if (padded_samples > 0)
            std::fprintf(stderr, " (last frame zero-padded by %zu samples)",
                         padded_samples);
        std::fprintf(stderr, "\n");
    }
    return 0;
}

// The DSP and codec constructors throw std::invalid_argument on a
// configuration they cannot honour (an allocation that does not fit, a band
// that folds over Nyquist). Report it and fail rather than letting the
// exception reach std::terminate with no message.
int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "Error: %s\n", e.what());
        return 1;
    }
}
