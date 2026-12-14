/**
 * @file gw_decode.cpp
 * @brief CLI: Groundwave passband float file -> WAV audio.
 *
 * Inverse of gw_encode. Reads the real float32 passband, down-converts it to
 * complex baseband and feeds a gw::CarrierRx, which finds the preamble, cuts
 * frames by counting symbols and returns packets; stream-0 packets go to the
 * Opus decoder and the audio is written as a WAV. Any file or signal made by
 * a gw::CarrierTx at the same -m/-f/-F/-s/-c decodes here, whichever program
 * wrote it.
 *
 * Exit status: 0 when every codeword after lock was accepted and lock was
 * never lost; 5 when the WAV was written but some codewords failed or lock was
 * lost (the counts are on stderr); 3 when no preamble was acquired, no frame
 * was decoded, no codeword was accepted, or the file ended with zero packets
 * delivered (one line on stderr says which); 1 for a usage or configuration
 * error, 2 for an unreadable input file, 4 when the WAV cannot be written.
 *
 * Usage:
 *   gw_decode -i input.raw -o output.wav [options]
 */
#include "wav_io.hpp"
#include "cli_link.hpp"
#include "types.hpp"
#include "ofdm.hpp"
#include "ldpc.hpp"
#include "carrier_link.hpp"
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
        "-m/-f/-F/-s/-c must match the encoder: they set the frame layout the\n"
        "receiver counts by. The mode of each frame is read from the frame.\n"
        "Exit status: 0 every codeword after lock was accepted and lock was\n"
        "  never lost; 5 the WAV was written but some codewords failed or lock\n"
        "  was lost (counts on stderr); 3 nothing decoded (no preamble, no\n"
        "  frame, no accepted codeword, or no packet); 1 usage or configuration\n"
        "  error; 2 unreadable input; 4 WAV not written.\n"
        "A file written by an older build (one codeword per frame, a single\n"
        "preamble) is refused.\n%s", cli::frameOptionUsage());
}

using cli::parseMod;
using cli::parseFec;

inline bool isPow2InRange(uint32_t n) {
    return n >= 64 && n <= 16384 && (n & (n - 1)) == 0;
}

/// Whether `total` samples are a whole number of frames with the preambles
/// the carrier puts before them (the first frame, then every `every`-th;
/// `every` of 0 means the first only).
bool fitsCarrierLayout(size_t total, size_t preamble, size_t frame, size_t every) {
    if (frame == 0) return false;
    for (size_t nf = total / frame; nf >= 1; --nf) {
        const size_t np = every ? (nf + every - 1) / every : 1;
        const size_t t  = np * preamble + nf * frame;
        if (t == total) return true;
        if (t < total) return false;
    }
    return false;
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
    cli::FrameOptions fo;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") { usage(); return 0; }
        if (a == "--no-mmse") { use_mmse = false; continue; }

        const bool takes_value =
            (a == "-i" || a == "-o" || a == "-m" || a == "-f" ||
             a == "-F" || a == "-s" || a == "-c" ||
             cli::isFrameOption(a));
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
        if (cli::isFrameOption(a)) {
            std::string e;
            if (!cli::parseFrameOption(a, v, fo, e)) {
                std::fprintf(stderr, "Error: %s\n", e.c_str());
                return 1;
            }
            continue;
        }
        bool ok = true;
        std::string perr;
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
        else if (a == "-F") ok = cli::takeU32(a, v, fft_size, perr);
        else if (a == "-s") ok = cli::takeU32(a, v, sample_rate, perr);
        else if (a == "-c") ok = cli::takeFloat(a, v, 0.0, false, cli::kFloatMax, center_hz, perr);
        if (!ok) {
            if (!perr.empty())
                std::fprintf(stderr, "Error: %s\n", perr.c_str());
            else
                std::fprintf(stderr, "Error: '%s' is not a valid value for %s.\n",
                             v.c_str(), a.c_str());
            return 1;
        }
    }
    if (in_path.empty() || out_path.empty()) { usage(); return 1; }
    {
        std::string e;
        if (!cli::resolveFrameOptions(fo, e)) {
            std::fprintf(stderr, "Error: %s\n", e.c_str());
            return 1;
        }
    }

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
    // Center frequency must sit inside (0, Nyquist) -- the IQ converter
    // ctor throws otherwise.
    const float nyquist = static_cast<float>(sample_rate) / 2.f;
    if (!(center_hz > 0.f && center_hz < nyquist)) {
        std::fprintf(stderr, "Error: center freq %.0f Hz must be inside "
                     "(0, %.0f) at this sample rate.\n",
                     static_cast<double>(center_hz),
                     static_cast<double>(nyquist));
        return 1;
    }
    const int mode = cli::requireCliLinkMode(mod, fec);
    if (mode < 0) return 1;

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
    // The same automatic bandwidth as gw_encode (autoSignalBandwidthHz), so
    // the OFDM allocation (target_bw_hz) and the down-converter's LPF agree
    // on both ends.
    const float signal_bw = autoSignalBandwidthHz(sample_rate, center_hz);
    ofdm.target_bw_hz = signal_bw;
    const CarrierLinkConfig cfg = cli::makeCliLinkConfig(ofdm, mode, use_mmse, fo.declared, fo.frame);

    // Which layout is the file in? Whole frames with the preambles the
    // carrier places: the current one. Otherwise, one preamble and then whole
    // single-codeword frames (what earlier builds of gw_encode wrote): refuse.
    // Neither: a cut-off file or other parameters; decode what is there and
    // say so.
    const size_t total_samples = passband.size();
    const size_t P = carrierPreambleSamples(cfg);
    const size_t F = carrierFrameSamples(cfg);
    const bool current_layout =
        fitsCarrierLayout(total_samples, P, F, cfg.preamble_every_frames);
    // The length of an older gw_encode file is only a hint, and a current
    // file (a lead-in, silence before it, samples after it) can satisfy the
    // same divisibility by chance. So the file is always tried with the
    // current receiver first, and the older-layout explanation is given only
    // when that decode produced nothing.
    bool old_layout_hint = false;
    if (!current_layout) {
        LDPCDecoder old_ldpc(fec, LDPCBlockSize::Short);
        OFDMModulator old_geom(ofdm);
        const size_t bps_sym = old_geom.bitsPerOFDMSymbol();
        if (bps_sym > 0) {
            const size_t sym_len = ofdm.symbolLength();
            const size_t old_cw  = ((old_ldpc.codewordBits() + bps_sym - 1) / bps_sym) * sym_len;
            const size_t old_pre = 10 * (static_cast<size_t>(ofdm.fft_size) / 4) + 2 * sym_len;
            old_layout_hint = total_samples > old_pre && old_cw > 0 &&
                              (total_samples - old_pre) % old_cw == 0;
        }
        std::fprintf(stderr,
            "Warning: %s does not end on a frame boundary of this carrier "
            "(truncated, or -m/-f/-F/-s/-c differ from the encoder's); "
            "decoding what is there.\n", in_path.c_str());
    }
    if (fsize % static_cast<long long>(sizeof(float)) != 0)
        std::fprintf(stderr, "Warning: %lld trailing bytes are not a whole "
                     "float32 sample and were ignored.\n",
                     fsize % static_cast<long long>(sizeof(float)));

    // IQ downconvert. Flush the linear-phase FIR with its group delay of
    // zeros so the last frame comes out whole; without this the final
    // (taps-1)/2 samples stay in the filter and the last frame of every file
    // was dropped.
    constexpr size_t DN_TAPS = 65;
    constexpr size_t GROUP_DELAY = (DN_TAPS - 1) / 2;
    IQDownconverter dn(sample_rate, center_hz, signal_bw * 0.5f, DN_TAPS);
    passband.insert(passband.end(), GROUP_DELAY, 0.f);
    ComplexBuf bb;
    dn.downconvert(passband.data(), passband.size(), bb);

    CarrierRx rx(cfg);

    // Opus decodes to any legal Opus rate regardless of the encoder's input
    // rate; use 48 kHz so the output WAV is always well-formed (the RF sample
    // rate is unrelated to the audio rate).
    constexpr uint32_t AUDIO_RATE = 48000;
    OpusConfig oc;
    oc.sample_rate = AUDIO_RATE;
    oc.channels    = 1;
    oc.bitrate     = 32000;
    oc.frame_ms    = 20.f;
    OpusAudioDecoder dec(oc);

    // Feed in blocks well under CarrierRx's two-second buffer; the result does
    // not depend on the block size.
    std::vector<float> all_pcm;
    uint64_t packets = 0, other_streams = 0, opus_failed = 0;
    auto drain = [&]() {
        LinkPacket pkt;
        while (rx.pop(pkt)) {
            if (pkt.stream != 0) { ++other_streams; continue; }
            ++packets;
            std::vector<float> pcm;
            if (dec.decode(pkt.data.data(), pkt.data.size(), pcm) > 0)
                all_pcm.insert(all_pcm.end(), pcm.begin(), pcm.end());
            else
                ++opus_failed;
        }
    };
    constexpr size_t kBlock = 4096;
    for (size_t pos = 0; pos < bb.size(); pos += kBlock) {
        rx.process(bb.data() + pos, std::min(kBlock, bb.size() - pos));
        drain();
    }
    drain();

    const CarrierRxStats& st = rx.stats();
    std::fprintf(stderr, "Frames: %llu, codewords accepted %llu of %llu, "
                 "packets %llu, lock losses %llu\n",
                 static_cast<unsigned long long>(st.frames),
                 static_cast<unsigned long long>(st.codewords_ok),
                 static_cast<unsigned long long>(st.codewords),
                 static_cast<unsigned long long>(packets),
                 static_cast<unsigned long long>(st.locks_lost));
    if (other_streams > 0)
        std::fprintf(stderr, "Note: %llu packets on streams other than 0 were "
                     "not decoded.\n", static_cast<unsigned long long>(other_streams));
    if (opus_failed > 0)
        std::fprintf(stderr, "Warning: Opus rejected %llu packets.\n",
                     static_cast<unsigned long long>(opus_failed));
    if (st.samples_rejected == 1)
        std::fprintf(stderr, "Warning: 1 input sample was not a valid number (or was impossibly "
                     "large) and was ignored. Check the input file.\n");
    else if (st.samples_rejected > 1)
        std::fprintf(stderr, "Warning: %llu input samples were not valid numbers (or were "
                     "impossibly large) and were ignored. Check the input file.\n",
                     static_cast<unsigned long long>(st.samples_rejected));

    if (old_layout_hint && (st.acquisitions == 0 || st.codewords_ok == 0)) {
        std::fprintf(stderr,
            "Error: %s is in the layout of an older gw_encode (one "
            "codeword per frame, one preamble at the start). This "
            "version decodes only the carrier layout; encode the audio "
            "again with the current gw_encode.\n", in_path.c_str());
        return 3;
    }
    if (st.acquisitions == 0) {
        std::fprintf(stderr, "Error: no preamble was acquired in %s (written "
                     "by gw_encode with the same -m/-f/-F/-s/-c?).\n",
                     in_path.c_str());
        return 3;
    }
    if (st.frames == 0) {
        std::fprintf(stderr, "Error: no frame was decoded: %s ends right after "
                     "the preamble (truncated?).\n", in_path.c_str());
        return 3;
    }
    if (st.codewords_ok == 0) {
        std::fprintf(stderr, "Error: no frame was decoded: none of %llu "
                     "codewords was accepted.\n",
                     static_cast<unsigned long long>(st.codewords));
        return 3;
    }
    if (packets == 0 || all_pcm.empty()) {
        std::fprintf(stderr, "Error: the file ended with zero packets "
                     "delivered.\n");
        return 3;
    }
    std::string wav_err;
    if (!wav::writeFloat16(out_path, all_pcm.data(), all_pcm.size(),
                           AUDIO_RATE, 1, &wav_err)) {
        std::fprintf(stderr, "Failed to write WAV: %s\n", wav_err.c_str());
        return 4;
    }
    std::fprintf(stderr, "Decoded %zu samples -> %s\n", all_pcm.size(), out_path.c_str());
    // Some codewords after lock failed, or lock was lost: the WAV is written
    // but has gaps. Say how many, and exit with a code of its own.
    if (st.codewords_ok < st.codewords || st.locks_lost > 0) {
        std::fprintf(stderr, "Warning: incomplete decode: %llu of %llu codewords "
                     "failed, %llu lock losses; the audio has gaps (exit status 5).\n",
                     static_cast<unsigned long long>(st.codewords - st.codewords_ok),
                     static_cast<unsigned long long>(st.codewords),
                     static_cast<unsigned long long>(st.locks_lost));
        return 5;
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
