/**
 * @file gw_decode.cpp
 * @brief CLI: Groundwave passband float file -> WAV audio.
 *
 * Inverse of gw_encode. Reads the real float32 passband, down-converts it to
 * complex baseband and feeds a gw::CarrierRx, which finds a preamble, reads
 * the mode and the frame counter from the pilots, and returns packets;
 * the packets of one stream go to the Opus decoder and the audio is written as a WAV,
 * (stream 0, or, where the station says it has none, the first one it announces and
 * sends; --stream picks another), in stereo when the stream's first packet is coded in stereo, else in mono.
 * Any file or signal made by a gw::CarrierTx on the stream air interface at
 * the same -F/-s/-c and preamble length decodes here, whichever program wrote
 * it. A file that starts or ends part way through a transmission decodes from
 * its first preamble to its last whole codeword.
 *
 * Exit status: 0 when every codeword after lock was accepted and lock was
 * never lost, or was lost once because the signal ended before the file did;
 * 5 when the WAV was written but some codewords failed or lock was
 * lost (the counts are on stderr); 3 when no lock was made, no frame
 * was decoded, no codeword was accepted, or the file ended with zero packets
 * delivered (one line on stderr says which); 1 for a usage or configuration
 * error, 2 for an input file that cannot be read or does not fit in memory, 4
 * when the WAV cannot be written.
 *
 * Usage:
 *   gw_decode -i input.raw -o output.wav [options]
 */
#include "wav_io.hpp"
#include "cli_link.hpp"
#include "cli_service.hpp"
#include "cli_stereo.hpp"
#include "cli_text.hpp"
#include "types.hpp"
#include "ofdm.hpp"
#include "carrier_link.hpp"
#include "opus_codec.hpp"
#include "iq_converter.hpp"

#include <algorithm>
#include <cstdio>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

using namespace gw;

namespace {

void usage() {
    cli::say(stderr,
        "gw_decode -i in.raw -o out.wav [-m mod] [-f rate] [-F fft] [-s sr] [-c freq]\n"
        "          [--no-mmse] [--side received|blend] [--stream n]\n"
        "  -m: bpsk|qpsk|qam16|qam64|qam256|qam1024|qam4096 (default: qpsk)\n"
        "  -f: 1/4 1/3 2/5 1/2 3/5 2/3 3/4 4/5 5/6 8/9 9/10 (default: 1/2)\n"
        "  -F: fft size, power of two (default: 256)\n"
        "  --pilot-spacing: the encoder's (default: 8)\n"
        "  -s: sample rate Hz (default: 48000)\n"
        "  -c: center frequency Hz (default: 12000)\n"
        "  --no-mmse: local pilot interpolation only (default: the Wiener\n"
        "             estimator, chosen per preamble against it)\n"
        "  --no-pilot-search: tune in at preambles alone (default: from the pilots\n"
        "             as well, without waiting for a preamble)\n"
        "  --side received|blend: what stands for the Side of a Mid and Side stream:\n"
        "             the received one alone, or (default) a blend with one made\n"
        "             from Mid where it is weak or missing\n"
        "  --stream n: the stream to decode, 0 to 6 (default: 0, or, where the station\n"
        "             says it has none, the first one it announces and sends)\n"
        "What the station says of itself, its name and its streams, is printed.\n"
        "-F/-s/-c must match the encoder. So should the preamble's length, which\n"
        "follows from -m/-f, --declare, and --long-syms: with another one the signal\n"
        "is found by its pilots alone, with --no-pilot-search not at all. The mode\n"
        "sent is read from the signal. Decoding may start before the first preamble\n"
        "in the file, with --no-pilot-search it starts there.\n"
        "The WAV is 16-bit at 48 kHz, two channels when the stream has a two-channel\n"
        "packet or a Mid and Side pair, one channel otherwise.\n"
        "Exit status: 0 every codeword after lock was accepted and lock was\n"
        "  not lost before the signal's end; 5 the WAV was written but some\n"
        "  codewords failed, of either layer in stereo, or lock was lost\n"
        "  (counts on stderr); 3 nothing\n"
        "  decoded (no lock, no frame, no accepted codeword, or no packet);\n"
        "  1 usage or configuration error;\n"
        "  2 the input cannot be read or does not fit in memory; 4 WAV not\n"
        "  written.\n%s", cli::frameOptionUsage());
}

using cli::parseMod;
using cli::parseFec;

inline bool isPow2InRange(uint32_t n) {
    return n >= 64 && n <= 16384 && (n & (n - 1)) == 0;
}

/// Whether `total` samples are a whole number of frames with the preambles
/// one of the three settings puts before them, followed by at most `tail`
/// samples: the first frame has one, and after it every `P_pre`-th (cadence),
/// frame 0 of each superframe (beacon), or no other (none).
bool fitsCarrierLayout(size_t total, size_t preamble, size_t frame, uint32_t P_pre,
                       size_t tail) {
    if (frame == 0 || P_pre == 0) return false;
    for (const AirPreambles how : {AirPreambles::Cadence, AirPreambles::Beacon, AirPreambles::None}) {
        for (size_t nf = total / frame; nf >= 1; --nf) {
            const size_t np = how == AirPreambles::None
                                  ? 1
                                  : static_cast<size_t>(airPreamblesIn(how, P_pre, 0, nf));
            const size_t t = np * preamble + nf * frame;
            if (t > total) continue;
            if (total - t <= tail) return true;
            break;
        }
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
    bool       pilot_search = true;

    // Every token must be recognized and every value-taking option must have
    // its value. A silently-ignored "-M qam16" decoded at the default QPSK
    // and failed every frame, with nothing to say which side was wrong --
    // the worst outcome for a tool whose parameters must match the encoder.
    cli::FrameOptions fo;
    bool received_side_only = false;
    cli::Listening station;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") { usage(); return 0; }
        if (a == "--no-mmse") { use_mmse = false; continue; }
        if (a == "--no-pilot-search") { pilot_search = false; continue; }

        if (a == "--preambles") {
            cli::say(stderr, "Error: --preambles is a transmitter's setting: the receiver "
                     "finds out what the station sends.\n");
            return 1;
        }

        const bool takes_value =
            (a == "-i" || a == "-o" || a == "-m" || a == "-f" ||
             a == "-F" || a == "-s" || a == "-c" || a == "--side" || a == "--stream" ||
             cli::isFrameOption(a));
        if (!takes_value) {
            cli::say(stderr, "Error: unknown option '%s'.\n", a.c_str());
            usage();
            return 1;
        }
        if (i + 1 >= argc) {
            cli::say(stderr, "Error: option '%s' requires a value.\n", a.c_str());
            usage();
            return 1;
        }
        const std::string v = argv[++i];
        if (cli::isFrameOption(a)) {
            std::string e;
            if (!cli::parseFrameOption(a, v, fo, e)) {
                cli::say(stderr, "Error: %s\n", e.c_str());
                return 1;
            }
            continue;
        }
        bool ok = true;
        std::string perr;
        if      (a == "-i") in_path = v;
        else if (a == "-o") out_path = v;
        else if (a == "-m") {
            mod = parseMod(v, ok); fo.mod_given = true;
            if (!ok) { cli::say(stderr, "Error: unknown modulation '%s'\n", v.c_str()); return 1; }
        }
        else if (a == "-f") {
            fec = parseFec(v, ok); fo.fec_given = true;
            if (!ok) { cli::say(stderr, "Error: unknown FEC rate '%s'\n", v.c_str()); return 1; }
        }
        else if (a == "--side") ok = cli::parseSideOption(v, received_side_only, perr);
        else if (a == "--stream") {
            ok = cli::takeU32(a, v, station.stream, perr) && station.stream < kServiceMaxStreams;
            station.given = true;
        }
        else if (a == "-F") ok = cli::takeU32(a, v, fft_size, perr);
        else if (a == "-s") ok = cli::takeU32(a, v, sample_rate, perr);
        else if (a == "-c") ok = cli::takeFloat(a, v, 0.0, false, cli::kFloatMax, center_hz, perr);
        if (!ok) {
            if (!perr.empty())
                cli::say(stderr, "Error: %s\n", perr.c_str());
            else
                cli::say(stderr, "Error: '%s' is not a valid value for %s.\n",
                             v.c_str(), a.c_str());
            return 1;
        }
    }
    if (in_path.empty() || out_path.empty()) { usage(); return 1; }
    // Writing the output would destroy the input, however either is spelled.
    std::error_code same_ec;
    if (std::filesystem::equivalent(in_path, out_path, same_ec)) {
        cli::say(stderr, "Error: -o %s is the input file itself; name another file "
                 "for the output.\n", out_path.c_str());
        return 1;
    }
    {
        std::string e;
        if (!cli::resolveFrameOptions(fo, e)) {
            cli::say(stderr, "Error: %s\n", e.c_str());
            return 1;
        }
        for (const std::string& n : fo.plan_notes)
            cli::say(stderr, "Note: %s: %s\n", fo.plan_path.c_str(), n.c_str());
        cli::applyPlanMode(fo, mod, fec);
    }

    if (!isPow2InRange(fft_size)) {
        cli::say(stderr, "Error: FFT size %u must be a power of two in [64, 16384].\n",
                     fft_size);
        return 1;
    }
    if (sample_rate < 8000 || sample_rate > 768000) {
        cli::say(stderr, "Error: sample rate %u Hz out of range [8000, 768000].\n",
                     sample_rate);
        return 1;
    }
    // Center frequency must sit inside (0, Nyquist) -- the IQ converter
    // ctor throws otherwise.
    const float nyquist = static_cast<float>(sample_rate) / 2.f;
    if (!(center_hz > 0.f && center_hz < nyquist)) {
        cli::say(stderr, "Error: center freq %.0f Hz must be inside "
                     "(0, %.0f) at this sample rate.\n",
                     static_cast<double>(center_hz),
                     static_cast<double>(nyquist));
        return 1;
    }
    const int mode = cli::requireToolMode(fo, mod, fec);
    if (mode < 0) return 1;

    // Slurp passband file (64-bit safe; check ftell and the short-read).
    FILE* fin = std::fopen(in_path.c_str(), "rb");
    if (!fin) {
        cli::say(stderr, "Error: cannot open %s: %s\n", in_path.c_str(), std::strerror(errno));
        return 2;
    }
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
        cli::say(stderr, "Error: cannot determine size of %s\n", in_path.c_str());
        std::fclose(fin);
        return 2;
    }
    // Room for the filter's tail too, so it is not added by copying the file.
    const size_t file_samples = static_cast<size_t>(fsize) / sizeof(float);
    std::vector<float> passband;
    passband.reserve(file_samples + (cli::kCliDownTaps - 1) / 2);
    passband.resize(file_samples);
    const size_t got = std::fread(passband.data(), sizeof(float), passband.size(), fin);
    std::fclose(fin);
    if (got != passband.size()) {
        cli::say(stderr, "Error: read %zu of %zu samples from %s.\n",
                     got, passband.size(), in_path.c_str());
        return 2;
    }

    OFDMParams ofdm;
    ofdm.fft_size    = static_cast<uint16_t>(fft_size);
    ofdm.modulation  = mod;
    ofdm.sample_rate = sample_rate;
    if (fo.pilot_spacing != 0) ofdm.pilot_spacing = static_cast<uint8_t>(fo.pilot_spacing);
    // The same automatic bandwidth as gw_encode (autoSignalBandwidthHz), so
    // the OFDM allocation (target_bw_hz) and the down-converter's LPF agree
    // on both ends.
    const float signal_bw = autoSignalBandwidthHz(sample_rate, center_hz);
    ofdm.target_bw_hz = signal_bw;
    CarrierLinkConfig cfg = cli::makeCliStreamConfig(ofdm, mode, use_mmse, fo.declared, fo.frame);
    cfg.search_without_preamble = pilot_search;

    // A whole file of this carrier is frames, their preambles, and at most the
    // closing silence. Anything else is decoded as far as it goes, and said.
    if (!fitsCarrierLayout(passband.size(), carrierPreambleSamples(cfg), carrierFrameSamples(cfg),
                           cfg.air.preamble_every_frames, cli::cliTailSamples(cfg)))
        cli::say(stderr,
            "Warning: %s is not a whole number of frames of this carrier (cut, or "
            "-F/-s/-c or the preamble's length differ from the encoder's); "
            "decoding what is there.\n", in_path.c_str());
    if (fsize % static_cast<long long>(sizeof(float)) != 0)
        cli::say(stderr, "Warning: %lld trailing bytes are not a whole "
                     "float32 sample and were ignored.\n",
                     fsize % static_cast<long long>(sizeof(float)));

    // IQ downconvert. Flush the linear-phase FIR with its group delay of
    // zeros so the last frame comes out whole; without this the final
    // (taps-1)/2 samples stay in the filter and the last frame of every file
    // was dropped.
    constexpr size_t GROUP_DELAY = (cli::kCliDownTaps - 1) / 2;
    IQDownconverter dn(sample_rate, center_hz, signal_bw * cli::kCliDownCutoff, cli::kCliDownTaps);
    passband.insert(passband.end(), GROUP_DELAY, 0.f);
    ComplexBuf bb;
    dn.downconvert(passband.data(), passband.size(), bb);

    CarrierRx rx(cfg);

    // Opus decodes to any legal Opus rate regardless of the encoder's input
    // rate; use 48 kHz so the output WAV is always well-formed (the RF sample
    // rate is unrelated to the audio rate).
    constexpr uint32_t AUDIO_RATE = 48000;
    std::vector<uint8_t> declared = fo.declared;
    declared.push_back(static_cast<uint8_t>(mode));
    cli::AudioReceiver audio(cfg, std::any_of(declared.begin(), declared.end(), [](uint8_t m) {
        const LinkMode* lm = linkMode(m);
        return lm && lm->hierarchy != 0;
    }), received_side_only);

    // Feed in blocks well under CarrierRx's two-second buffer; the result does
    // not depend on the block size.
    std::vector<float> all_pcm;   // interleaved left and right
    std::vector<LinkPacket> batch;
    uint64_t packets = 0, other_streams = 0;
    auto drain = [&]() {
        station.follow(rx);
        LinkPacket pkt;
        while (rx.pop(pkt)) {
            if (!station.take(pkt.stream)) { ++other_streams; continue; }
            ++packets;
            batch.push_back(std::move(pkt));
        }
        audio.take(rx, station.stream, batch, all_pcm);
    };
    // Codewords that failed in silent frames (20 dB under the loudest) with no
    // louder frame after them: the signal ended before the file does.
    uint64_t failed_at_end = 0;
    float loudest = 0.f;
    constexpr size_t kBlock = 4096;
    for (size_t pos = 0; pos < bb.size(); pos += kBlock) {
        rx.process(bb.data() + pos, std::min(kBlock, bb.size() - pos));
        for (const CarrierRxFrame& f : rx.takeFrames()) {
            loudest = std::max(loudest, f.power);
            failed_at_end = f.power < 0.01f * loudest ? failed_at_end + f.stream.failed + f.stream.lost +
                                                            f.weak.failed + f.weak.lost
                                                      : 0;
        }
        drain();
    }
    drain();
    audio.finish(all_pcm);
    const StereoTotals totals = audio.decoder().totals();

    // Frames that were cut again after the receiver found a mode change count once.
    CarrierRxStats st = rx.stats();
    st.frames    -= st.frames_again;
    st.codewords -= st.codewords_again;
    cli::say(stderr, "Frames: %llu, codewords accepted %llu of %llu, "
                 "packets %llu, lock losses %llu\n",
                 static_cast<unsigned long long>(st.frames),
                 static_cast<unsigned long long>(st.codewords_ok),
                 static_cast<unsigned long long>(st.codewords),
                 static_cast<unsigned long long>(packets),
                 static_cast<unsigned long long>(st.locks_lost));
    const CarrierRxLayerStats& side = st.layer[1];
    if (side.codewords > 0)
        cli::say(stderr, "Side's layer: codewords accepted %llu of %llu\n",
                 static_cast<unsigned long long>(side.decoded),
                 static_cast<unsigned long long>(side.codewords - side.again));
    const uint64_t bad = st.codewords - st.codewords_ok + side.bad();
    station.report();
    if (other_streams > 0)
        cli::say(stderr, "Note: %llu packets on streams other than %u were "
                     "not decoded (--stream picks one).\n",
                     static_cast<unsigned long long>(other_streams), static_cast<unsigned>(station.stream));
    if (totals.rejected > 0)
        cli::say(stderr, "Warning: Opus rejected %llu packets.\n",
                     static_cast<unsigned long long>(totals.rejected));
    if (audio.decoder().sidesRefused() > 0)
        cli::say(stderr, "Warning: %llu Sides could not be used.\n",
                     static_cast<unsigned long long>(audio.decoder().sidesRefused()));
    if (st.samples_rejected == 1)
        cli::say(stderr, "Warning: 1 input sample was not a valid number (or was impossibly "
                     "large) and was ignored. Check the input file.\n");
    else if (st.samples_rejected > 1)
        cli::say(stderr, "Warning: %llu input samples were not valid numbers (or were "
                     "impossibly large) and were ignored. Check the input file.\n",
                     static_cast<unsigned long long>(st.samples_rejected));

    if (st.acquisitions == 0) {
        uint64_t failed = 0;
        for (const uint64_t n : st.acq_failed) failed += n;
        // Without --no-pilot-search a signal is also found by its pilots.
        const char* const found = pilot_search ? "a signal" : "a preamble";
        if (failed == 0 && rx.state() == CarrierRxState::Acquiring)
            cli::say(stderr, "Error: %s was found, but %s ended before the "
                         "receiver could tune in (it needs at least %u whole frames of "
                         "it).\n", found, in_path.c_str(),
                         static_cast<unsigned>(kAirAcquireMinFrames));
        else if (st.acq_attempts + st.air_attempts > 0)
            cli::say(stderr, "Error: %s was found in %s, but the receiver could "
                         "not tune in (damaged, or -F/-s/-c or the preamble's length differ "
                         "from the encoder's).\n", found, in_path.c_str());
        else
            cli::say(stderr, "Error: no %s was acquired in %s (written "
                         "by gw_encode with the same -F/-s/-c and preamble length?).\n",
                         pilot_search ? "signal" : "preamble", in_path.c_str());
        return 3;
    }
    if (st.frames == 0) {
        cli::say(stderr, "Error: no frame was decoded: %s ends right after "
                     "the receiver tuned in (truncated?).\n", in_path.c_str());
        return 3;
    }
    if (st.codewords_ok == 0) {
        cli::say(stderr, "Error: no frame was decoded: none of %llu "
                     "codewords was accepted.\n",
                     static_cast<unsigned long long>(st.codewords));
        return 3;
    }
    if (packets == 0 || all_pcm.empty()) {
        cli::say(stderr, "Error: the file ended with zero packets "
                     "delivered.\n");
        return 3;
    }
    // Left and right are the same in a mono program, bit for bit: one of them
    // is the program.
    const unsigned channels = audio.wide() ? 2u : 1u;
    if (channels == 1) {
        for (size_t i = 0; 2 * i < all_pcm.size(); ++i) all_pcm[i] = all_pcm[2 * i];
        all_pcm.resize(all_pcm.size() / 2);
    }
    std::string wav_err;
    if (!wav::writeFloat16(out_path, all_pcm.data(), all_pcm.size(),
                           AUDIO_RATE, static_cast<uint16_t>(channels), &wav_err)) {
        cli::say(stderr, "Failed to write WAV: %s\n", wav_err.c_str());
        return 4;
    }
    cli::say(stderr, "Decoded %zu samples%s -> %s (%s)\n", all_pcm.size() / channels,
             channels == 2 ? " per channel" : "", out_path.c_str(),
             channels == 2 ? "2 channels, stereo" : "1 channel, mono");
    if (totals.pairs > 0)
        cli::say(stderr, "Mid and Side: %llu pairs, %llu Sides lost, %llu Sides late, "
                     "true Side %.0f %%\n",
                     static_cast<unsigned long long>(totals.pairs),
                     static_cast<unsigned long long>(totals.sides_lost),
                     static_cast<unsigned long long>(totals.sides_late),
                     100.0 * totals.side_share);
    // The signal went away once, for good, and nothing failed before that: the
    // transmission is whole and the file goes on after it.
    if (st.locks_lost == 1 && st.signal_gone == 1 && rx.state() == CarrierRxState::Searching &&
        bad == failed_at_end) {
        cli::say(stderr, "Note: the signal ends before %s does.\n", in_path.c_str());
        return 0;
    }
    // Some codewords after lock failed, or lock was lost: the WAV is written
    // but has gaps. Say how many, and exit with a code of its own.
    if (bad == side.bad() && bad > 0 && st.locks_lost == 0) {
        cli::say(stderr, "Warning: %llu of %llu codewords of Side's layer failed; where they did, "
                     "the stereo is made from Mid (exit status 5).\n",
                     static_cast<unsigned long long>(bad),
                     static_cast<unsigned long long>(side.codewords - side.again));
        return 5;
    }
    if (bad > 0 || st.locks_lost > 0) {
        cli::say(stderr, "Warning: incomplete decode: %llu of %llu codewords "
                     "failed, %llu lock losses; the audio has gaps (exit status 5).\n",
                     static_cast<unsigned long long>(bad),
                     static_cast<unsigned long long>(st.codewords + side.codewords - side.again),
                     static_cast<unsigned long long>(st.locks_lost));
        return 5;
    }
    return 0;
}

// The DSP and codec constructors throw std::invalid_argument on a
// configuration they cannot honor (an allocation that does not fit, a band
// that folds over Nyquist). Report it and fail rather than letting the
// exception reach std::terminate with no message.
int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::bad_alloc&) {
        cli::say(stderr, "Error: not enough memory. gw_decode holds the whole input "
                 "file and its audio in memory; decode a shorter file.\n");
        return 2;
    } catch (const std::exception& e) {
        cli::say(stderr, "Error: %s\n", e.what());
        return 1;
    }
}
