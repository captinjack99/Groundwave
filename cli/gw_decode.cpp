/**
 * @file gw_decode.cpp
 * @brief CLI: Groundwave baseband float file → WAV audio.
 *
 * Inverse of gw_encode. Reads passband floats, downconverts to baseband,
 * runs OFDM demodulation, soft demap, deinterleave, LDPC decode, frame
 * parse, Opus decode, and writes WAV.
 *
 * Usage:
 *   gw_decode -i input.raw -o output.wav [options]
 */
#include "wav_io.hpp"
#include "types.hpp"
#include "ofdm.hpp"
#include "frame.hpp"
#include "ldpc.hpp"
#include "interleaver.hpp"
#include "opus_codec.hpp"
#include "iq_converter.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

void usage() {
    std::fprintf(stderr,
        "gw_decode -i in.raw -o out.wav [-m mod] [-f rate] [-F fft] [-s sr] [-c freq]\n"
        "          [--no-mmse]\n"
        "  -m: bpsk|qpsk|qam16|qam64|qam256|qam1024|qam4096 (default: qpsk)\n"
        "  -f: 1/4 1/3 2/5 1/2 3/5 2/3 3/4 4/5 5/6 8/9 9/10 (default: 1/2)\n"
        "  -F: fft size, power of two (default: 256)\n"
        "  -s: sample rate Hz (default: 48000)\n"
        "  -c: center frequency Hz (default: 12000)\n"
        "  --no-mmse: local pilot interpolation only (default: the Wiener\n"
        "             estimator, chosen per preamble against it)\n"
        "Note: parameters must match those used at encode time.\n");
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

// MUST match gw_encode's parseFec exactly — the previous decoder table
// listed only 5 of the 11 rates and silently fell back to 1/2, so a stream
// encoded at e.g. 2/3 decoded at the wrong rate and every frame failed CRC
// with no warning.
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

} // anonymous

static int run(int argc, char** argv) {
    std::string in_path, out_path;
    Modulation mod = Modulation::QPSK;
    FECRate    fec = FECRate::Rate_1_2;
    uint32_t   fft_size = 256;
    uint32_t   sample_rate = 48000;
    float      center_hz = 12000.f;
    bool       use_mmse = true;   // Wiener channel estimation, as the GUI engine

    // Every token must be recognised and every value-taking option must have
    // its value. A silently-ignored "-M qam16" decoded at the default QPSK
    // and failed every frame, with nothing to say which side was wrong --
    // the worst outcome for a tool whose parameters must match the encoder.
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") { usage(); return 0; }
        if (a == "--no-mmse") { use_mmse = false; continue; }

        const bool takes_value =
            (a == "-i" || a == "-o" || a == "-m" || a == "-f" ||
             a == "-F" || a == "-s" || a == "-c");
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
        else if (a == "-c") ok = parseFloat(v, center_hz);
        if (!ok) {
            std::fprintf(stderr, "Error: '%s' is not a valid value for %s.\n",
                         v.c_str(), a.c_str());
            return 1;
        }
    }
    if (in_path.empty() || out_path.empty()) { usage(); return 1; }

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
    // Center frequency must sit inside (0, Nyquist) — the IQ converter
    // ctor throws otherwise (uncaught → terminate, no message).
    const float nyquist = static_cast<float>(sample_rate) / 2.f;
    if (!(center_hz > 0.f && center_hz < nyquist)) {
        std::fprintf(stderr, "Error: center freq %.0f Hz must be inside "
                     "(0, %.0f) at this sample rate.\n",
                     static_cast<double>(center_hz),
                     static_cast<double>(nyquist));
        return 1;
    }

    // Slurp passband file (64-bit safe; check ftell and the short-read).
    FILE* fin = std::fopen(in_path.c_str(), "rb");
    if (!fin) { std::fprintf(stderr, "Cannot open %s\n", in_path.c_str()); return 2; }
    std::fseek(fin, 0, SEEK_END);
    long long fsize = static_cast<long long>(
#ifdef _WIN32
        _ftelli64(fin)
#else
        ftello(fin)
#endif
    );
    std::fseek(fin, 0, SEEK_SET);
    if (fsize < 0) {
        std::fprintf(stderr, "Error: cannot determine size of %s\n", in_path.c_str());
        std::fclose(fin);
        return 2;
    }
    std::vector<float> passband(static_cast<size_t>(fsize) / sizeof(float));
    const size_t got = std::fread(passband.data(), sizeof(float), passband.size(), fin);
    std::fclose(fin);
    if (got != passband.size()) {
        std::fprintf(stderr, "Error: read %zu of %zu samples from %s.\n",
                     got, passband.size(), in_path.c_str());
        return 2;
    }

    OFDMParams ofdm;
    ofdm.fft_size    = static_cast<uint16_t>(fft_size);
    ofdm.modulation  = mod;
    ofdm.sample_rate = sample_rate;

    // IQ downconvert. Mirror gw_encode's bandwidth derivation so the
    // OFDM allocation (target_bw_hz) and the LPF agree on both ends.
    const float signal_bw = 2.f * 0.8f * std::min(center_hz, nyquist - center_hz);
    ofdm.target_bw_hz = signal_bw;
    constexpr size_t DN_TAPS = 65;
    IQDownconverter dn(sample_rate, center_hz, signal_bw * 0.5f, DN_TAPS);
    // Flush the linear-phase FIR with its group delay of zeros so the last
    // codeword comes out whole; without this the final (taps-1)/2 samples
    // stay in the filter and the last frame of every file was dropped.
    constexpr size_t GROUP_DELAY = (DN_TAPS - 1) / 2;
    passband.insert(passband.end(), GROUP_DELAY, 0.f);
    ComplexBuf bb;
    dn.downconvert(passband.data(), passband.size(), bb);

    OFDMDemodulator demod(ofdm);
    if (use_mmse) demod.enableMMSE();
    OFDMModulator   mod_ref(ofdm);   // for bitsPerOFDMSymbol (TX geometry)
    OFDMSynchronizer sync(ofdm);

    // Acquire on the preamble gw_encode writes at the head of the stream,
    // as a live receiver does: fineSync's wide scan finds the long-preamble
    // body, and the two long symbols give the channel, noise and CFO
    // estimates every payload symbol is equalised with.
    //
    // fineSync reports the correlation peak, i.e. the centre of the filter
    // response, and a window opened there cuts off the response's precursor
    // (inter-symbol interference, worst when a symbol's energy bunches at
    // its start). The ISI-free range for a response shorter than the CP is
    // [peak - cp + spread/2, peak - spread/2]; the window is opened in its
    // middle, cp/2 before the peak.
    const size_t sym_len     = ofdm.symbolLength();
    const size_t cp          = ofdm.cpLength();
    const size_t short_total = 10 * (ofdm.fft_size / 4);
    const size_t pre_need    = short_total + 2 * sym_len;
    const size_t backoff     = cp / 2;
    size_t data_start = 0;
    {
        // The preamble opens the file; scan its span plus the filter delay
        // and a few symbols of slack.
        const size_t head_len = std::min(bb.size(), pre_need + 4 * sym_len);
        if (head_len < pre_need) {
            std::fprintf(stderr, "Error: %s is too short to hold a preamble.\n",
                         in_path.c_str());
            return 3;
        }
        const ComplexBuf head(bb.begin(), bb.begin() + static_cast<ptrdiff_t>(head_len));
        SyncResult fr;
        if (!sync.fineSync(head, static_cast<int>(head_len / 2), fr, head_len) ||
            !fr.valid) {
            std::fprintf(stderr, "Error: no preamble found at the start of %s "
                         "(was it written by this version of gw_encode with "
                         "the same -F/-s/-c?).\n", in_path.c_str());
            return 3;
        }
        long ps = static_cast<long>(fr.timing_offset) - static_cast<long>(cp)
                - static_cast<long>(short_total) - static_cast<long>(backoff);
        if (ps < 0) {
            // The preamble sits closer to the file start than the back-off:
            // pad the front so the window keeps the same position.
            bb.insert(bb.begin(), static_cast<size_t>(-ps), ComplexSample(0.f, 0.f));
            ps = 0;
        }
        const size_t pre_start = static_cast<size_t>(ps);
        if (pre_start + pre_need > bb.size()) {
            std::fprintf(stderr, "Error: preamble in %s is truncated.\n",
                         in_path.c_str());
            return 3;
        }
        const ComplexBuf longp(
            bb.begin() + static_cast<ptrdiff_t>(pre_start + short_total),
            bb.begin() + static_cast<ptrdiff_t>(pre_start + pre_need));
        if (!demod.processPreamble(longp)) {
            std::fprintf(stderr, "Error: preamble in %s could not be "
                         "processed.\n", in_path.c_str());
            return 3;
        }
        data_start = pre_start + pre_need;
    }

    LDPCDecoder ldpc(fec, LDPCBlockSize::Short);
    BitInterleaver inter(ldpc.codewordBits());

    // Opus decodes to any legal Opus rate regardless of the encoder's
    // input rate; use 48 kHz so the output WAV is always well-formed
    // (the RF sample rate is unrelated to the audio rate).
    constexpr uint32_t AUDIO_RATE = 48000;
    OpusConfig oc;
    oc.sample_rate = AUDIO_RATE;
    oc.channels    = 1;
    oc.bitrate     = 32000;
    oc.frame_ms    = 20.f;
    OpusAudioDecoder dec(oc);

    // Each codeword spans ceil(codewordBits / bitsPerOFDMSymbol) whole OFDM
    // symbols (modulateBits leaves the unused carriers of the last one
    // empty; their LLRs are dropped here). Aggregate the LLRs across
    // that span before deinterleave + LDPC decode.
    const size_t cw_bits     = ldpc.codewordBits();
    const size_t bps_per_sym = mod_ref.bitsPerOFDMSymbol();
    if (bps_per_sym == 0) {
        std::fprintf(stderr, "Error: degenerate OFDM config (no data bins)\n");
        return 1;
    }
    const size_t syms_per_cw    = (cw_bits + bps_per_sym - 1) / bps_per_sym;
    const size_t samples_per_cw = syms_per_cw * sym_len;

    // The transmitted frame occupies exactly payloadBytes() = floor(k/8)
    // bytes of the info block, and FrameParser reads the CRC from the last
    // four bytes of whatever length it is handed -- so it must be handed
    // payloadBytes(), never infoBytes() = ceil(k/8), whose extra padding
    // byte would move the CRC field and fail every frame at the six rates
    // whose k is not a multiple of 8.
    const size_t payload_bytes = ldpc.payloadBytes();

    std::vector<float> all_pcm;
    size_t frames_ok = 0, frames_bad = 0, frames_converged = 0;
    size_t pos = data_start;
    while (pos + samples_per_cw <= bb.size()) {
        std::vector<float> all_llrs;
        all_llrs.reserve(syms_per_cw * bps_per_sym);
        for (size_t s = 0; s < syms_per_cw; ++s) {
            ComplexBuf sym(
                bb.begin() + static_cast<ptrdiff_t>(pos + s * sym_len),
                bb.begin() + static_cast<ptrdiff_t>(pos + (s + 1) * sym_len));
            std::vector<float> llrs;
            demod.demodulateSoft(sym, llrs, demod.noiseVariance());
            all_llrs.insert(all_llrs.end(), llrs.begin(), llrs.end());
        }
        pos += samples_per_cw;

        all_llrs.resize(cw_bits, 0.f);
        std::vector<float> deint(cw_bits);
        inter.deinterleave(all_llrs.data(), deint.data());

        // decodePayload() writes the payload REGARDLESS of convergence, so
        // the frame CRC decides acceptance; a non-converged block very often
        // carries bit-exact information bits.
        std::vector<uint8_t> info(payload_bytes);
        const LDPCDecodeResult dr = ldpc.decodePayload(deint.data(), info.data());
        if (dr.converged) ++frames_converged;

        // Parse frame and decode Opus
        ParsedFrame pf;
        if (FrameParser::parse(info.data(), info.size(), pf) && pf.crc_ok) {
            ++frames_ok;
            for (const auto& pkt : pf.packets) {
                std::vector<float> pcm;
                size_t n = dec.decode(pkt.data.data(), pkt.data.size(), pcm);
                if (n > 0) all_pcm.insert(all_pcm.end(), pcm.begin(), pcm.end());
            }
        } else {
            ++frames_bad;
            // Keep the output on the stream's time line: conceal the lost
            // frame rather than splicing the neighbours together.
            std::vector<float> pcm;
            if (dec.decodePLC(pcm) > 0)
                all_pcm.insert(all_pcm.end(), pcm.begin(), pcm.end());
        }
    }
    // The filter flush and the window back-off leave a few samples after the
    // last codeword; more than that is a truncated final codeword.
    const size_t leftover = bb.size() - std::min(bb.size(), pos);
    if (leftover > GROUP_DELAY + backoff)
        std::fprintf(stderr, "Warning: %zu trailing samples do not form a whole "
                     "codeword (truncated file?) and were ignored.\n", leftover);

    // Frame acceptance is the CRC, never the LDPC syndrome; the convergence
    // count is reported alongside it purely as a decoder diagnostic.
    std::fprintf(stderr, "Frames: %zu ok, %zu failed CRC (LDPC converged on "
                 "%zu of %zu)\n",
                 frames_ok, frames_bad, frames_converged,
                 frames_ok + frames_bad);
    if (all_pcm.empty()) {
        std::fprintf(stderr, "No frames decoded successfully\n");
        return 3;
    }
    std::string wav_err;
    if (!wav::writeFloat16(out_path, all_pcm.data(), all_pcm.size(),
                           AUDIO_RATE, 1, &wav_err)) {
        std::fprintf(stderr, "Failed to write WAV: %s\n", wav_err.c_str());
        return 4;
    }
    std::fprintf(stderr, "Decoded %zu samples -> %s\n", all_pcm.size(), out_path.c_str());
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
