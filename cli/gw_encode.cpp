/**
 * @file gw_encode.cpp
 * @brief CLI: WAV audio -> Groundwave real passband file (float32).
 *
 * Reads a WAV input, encodes it with Opus (a two-channel program in stereo,
 * cli_stereo.hpp), pushes the packets to a
 * gw::CarrierTx (stream 0) and writes the frames it emits, up-converted to a
 * real passband at the center frequency, as float32 samples. The file is the
 * carrier's on-air layout from superframe 0, frame 0:
 *
 *     [preamble] frame frame ... frame [preamble] frame ... silence
 *
 * with a preamble before the first frame and before the frames --preambles
 * names: frame 0 of each superframe (beacon, the default), every frame whose
 * counter is a multiple of the plan's preamble interval (cadence), or no other
 * (none). See carrier_link.hpp. Frames follow until the last
 * codeword has left the interleaver and the file is long enough to tune in to,
 * then one OFDM symbol of silence. Any receiver built on gw::CarrierRx decodes
 * it, gw_decode and gw_modem included, given the same -F/-s/-c and preamble
 * length.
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
 *   --stereo <auto|mono|opus|ms>, --content <music|voice>
 *   --layers <strong+weak> [--alpha 1|2] [--mid-bps bps] [--side-bps bps]
 *   --station <name>, --stream-name <name> : sent in the service descriptor
 *   -c <center freq Hz>
 *   --preambles <beacon|cadence|none>
 *   --headless  : do not print progress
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
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gw;

namespace {

void usage() {
    cli::say(stderr,
        "gw_encode -i in.wav -o out.raw [-m mod] [-f rate] [-F fft] [-s sr] [-b bps] [-c freq] [--headless]\n"
        "  -m: bpsk|qpsk|qam16|qam64|qam256|qam1024|qam4096 (default: qpsk)\n"
        "  -f: 1/4 1/3 2/5 1/2 3/5 2/3 3/4 4/5 5/6 8/9 9/10 (default: 1/2)\n"
        "      Only the -m/-f pairs in the link mode table are accepted; any\n"
        "      other pair is refused with the list.\n"
        "  -F: fft size, power of two (default: 256)\n"
        "  --pilot-spacing: a pilot every N carriers, 2 to 32 (default: 8); the decoder\n"
        "      is given the same\n"
        "  -s: sample rate Hz (default: 48000)\n"
        "  -b: opus bitrate bps (default: 24000, or the most the mode carries\n"
        "      when that is less; at least 6000). Not with --layers\n"
        "  -c: center frequency Hz for IQ upconvert (default: 12000)\n"
        "  --station, --stream-name: names a listener sees, at most 31 bytes of UTF-8\n"
        "      each. The stream's form, content, and packet length are always sent\n"
        "  --headless: suppress progress output on stderr (errors and warnings still\n"
        "      print)\n"
        "%s%s%s"
        "The output is the carrier's stream (a preamble first; the plan sets the\n"
        "frame's length, --preambles how often a preamble recurs) as real float32\n"
        "passband, followed by one OFDM symbol of silence. Decode it with gw_decode\n"
        "or any receiver built on CarrierRx, using the same -F/-s/-c and the same\n"
        "preamble length (-m/-f, or --long-syms).\n"
        "Input WAV: PCM 16/24/32-bit or IEEE float 32-bit, plain or\n"
        "WAVE_FORMAT_EXTENSIBLE, at an Opus rate (8/12/16/24/48 kHz), 1-2 ch.\n"
        "Exit status: 0 the file was written\n"
        "  1 usage or configuration error (also a mode too slow for Opus, and -o\n"
        "    naming the input file)\n"
        "  2 the input cannot be read, is not at an Opus rate or not 1-2 channels,\n"
        "    holds no audio, or does not fit in memory\n"
        "  3 the output file cannot be created\n"
        "  4 the Opus encoder failed, or the link refused a packet\n"
        "  5 writing the output failed (disk full or device removed)\n", cli::preambleOptionUsage(),
        cli::stereoOptionUsage(), cli::frameOptionUsage());
}

using cli::parseMod;
using cli::parseFec;

/// Frames a file holds at the least: what a receiver needs to tune in to a
/// clear signal, and one more.
constexpr uint64_t kMinFileFrames = kAirAcquireMinFrames + 1;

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
    bool       bps_given = false;
    float      center_hz = 12000.f;
    bool       headless = false;

    cli::FrameOptions fo;
    cli::StereoOptions so;
    ServiceDescriptor service;   // what the file says of itself
    service.streams.resize(1);

    // Every token must be recognized and every value-taking option must have
    // its value: silently ignoring "-M qam16" encoded at the default QPSK and
    // exited 0, and the matching gw_decode then failed every frame with no
    // way to tell which side was misconfigured.
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") { usage(); return 0; }
        if (a == "--headless") { headless = true; continue; }

        const bool takes_value =
            (a == "-i" || a == "-o" || a == "-m" || a == "-f" ||
             a == "-F" || a == "-s" || a == "-b" || a == "-c" ||
             cli::isServiceNameOption(a) ||
             cli::isFrameOption(a) || cli::isStereoOption(a));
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
        if (cli::isStereoOption(a)) {
            std::string e;
            if (!cli::parseStereoOption(a, v, so, e)) {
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
        else if (cli::isServiceNameOption(a)) cli::takeServiceName(a, v, service);
        else if (a == "-F") ok = cli::takeU32(a, v, fft_size, perr);
        else if (a == "-s") ok = cli::takeU32(a, v, sample_rate, perr);
        else if (a == "-b") { ok = cli::takeU32(a, v, opus_bps, perr); bps_given = true; }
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

    // Validate numeric args BEFORE constructing the DSP objects, which
    // throw on invalid input. Fail cleanly.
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
    if (opus_bps < 6000 || opus_bps > 510000) {
        cli::say(stderr, "Error: opus bitrate %u out of range [6000, 510000].\n",
                     opus_bps);
        return 1;
    }
    // Center frequency must sit inside (0, Nyquist) -- the IQUpconverter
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
    const std::string mode_name = cli::toolModeName(fo, mod, fec);
    if (fo.layered_mode != 0 && bps_given) {
        cli::say(stderr, "Error: -b does not go with --layers: give --mid-bps and "
                 "--side-bps.\n");
        return 1;
    }

    // Read WAV
    std::vector<float> pcm;
    wav::WavInfo info{};
    std::string wav_err;
    if (!wav::readFloat(in_path, pcm, info, &wav_err)) {
        cli::say(stderr, "Failed to read WAV: %s\n", wav_err.c_str());
        return 2;
    }
    if (!headless) {
        cli::say(stderr, "Input: %u Hz, %u channels, %u frames, %u-bit %s%s\n",
                     info.sample_rate, info.channels, info.num_frames, info.bits,
                     info.is_float ? "float" : "PCM",
                     info.extensible ? " (extensible)" : "");
    }
    if (info.declared_frames > info.num_frames)
        cli::say(stderr, "Warning: %s is cut off: it holds %u of the %u sample frames "
                 "its header declares; only those are encoded.\n",
                 in_path.c_str(), info.num_frames, info.declared_frames);

    // Opus only supports a fixed set of sample rates and 1-2 channels;
    // the OpusAudioEncoder ctor THROWS otherwise.
    if (!isOpusRate(info.sample_rate)) {
        cli::say(stderr,
            "Error: input sample rate %u Hz is not supported by Opus "
            "(need 8000/12000/16000/24000/48000). Resample the WAV first.\n",
            info.sample_rate);
        return 2;
    }
    if (info.channels < 1 || info.channels > 2) {
        cli::say(stderr, "Error: input has %u channels; Opus needs 1 or 2.\n",
                     info.channels);
        return 2;
    }

    // The carrier. target_bw_hz keeps the active subcarriers inside the
    // passband around center_hz (autoSignalBandwidthHz, the same rule as
    // gw_decode, gw_modem, and the engine, so their allocations agree by
    // default).
    OFDMParams ofdm;
    ofdm.fft_size    = static_cast<uint16_t>(fft_size);
    ofdm.modulation  = mod;
    ofdm.sample_rate = sample_rate;
    if (fo.pilot_spacing != 0) ofdm.pilot_spacing = static_cast<uint8_t>(fo.pilot_spacing);
    ofdm.target_bw_hz = autoSignalBandwidthHz(sample_rate, center_hz);
    const CarrierLinkConfig cfg = cli::makeCliStreamConfig(ofdm, mode, true, fo.declared, fo.frame);
    const std::string mode_problem = carrierModeProblem(cfg, static_cast<uint8_t>(mode));
    if (!mode_problem.empty()) {
        cli::say(stderr, "Error: %s\n", mode_problem.c_str());
        return 1;
    }
    CarrierTx tx(cfg);

    // The descriptor takes up to 1 % of the strong layer. Its size does not
    // depend on the stream's form, which is chosen below.
    so.service_share = cli::serviceShare(cfg, static_cast<uint8_t>(mode), service);

    // Net payload rate of the mode, preamble cost included.
    const double net_bps = carrierNetBitrate(cfg, static_cast<uint8_t>(mode));
    if (net_bps <= 0.0) {
        cli::say(stderr, "Error: %s carries nothing on this plan.\n", mode_name.c_str());
        return 1;
    }
    // Without -b the Opus bitrate is fitted to it (never above 24 kbps).
    if (!bps_given && fo.layered_mode == 0) {
        opus_bps = cli::fitOpusBps(net_bps * (1.0 - so.service_share));
        if (opus_bps < 6000) {
            cli::say(stderr,
                "Error: %s carries %.0f bit/s at -F %u, -s %u: too little "
                "for Opus at its 6000 bps minimum.\n"
                "       Pick a weaker-protection -f (higher rate) or a larger FFT.\n",
                mode_name.c_str(), net_bps, fft_size, sample_rate);
            return 1;
        }
        if (!headless)
            cli::say(stderr, "Opus bitrate %u bps (fitted to the mode).\n", opus_bps);
    }

    // Opus. Constant bitrate: the packet size the capacity check computes is
    // the size the encoder produces. (Unconstrained VBR peaks well past its
    // nominal rate; the link would carry it, but the check could not promise
    // it.)
    OpusConfig oc;
    oc.sample_rate = info.sample_rate;
    oc.channels    = static_cast<uint8_t>(info.channels);
    oc.bitrate     = opus_bps;
    oc.frame_ms    = cli::kCliFrameMs;
    oc.vbr         = false;
    // Inband FEC (LBRR) exists only on the SILK path, so asking for it on a
    // music stream produces nothing but a warning.
    oc.content     = so.voice ? OpusContentType::Voice : OpusContentType::Music;
    oc.application = so.voice ? OpusApplication::VoIP : OpusApplication::Audio;
    oc.inband_fec  = so.voice;
    // Stereo or mono by the content and the rate, as the modem application
    // decides it, unless --stereo says.
    cli::SendPlan plan;
    std::string plan_err;
    if (!cli::planSend(so, cfg, static_cast<uint8_t>(mode), mode_name, info.channels,
                       info.sample_rate, opus_bps, plan, plan_err)) {
        cli::say(stderr, "Error: %s\n", plan_err.c_str());
        return 1;
    }
    if (info.channels == 2 && plan.form == StereoForm::Mono &&
        so.choice == cli::StereoChoice::Auto) {
        const uint32_t need = stereoNeededBps(so.voice, oc.frame_ms);
        if (bps_given)
            cli::say(stderr, "Warning: at %u bps this stereo input is sent as mono; stereo "
                             "needs %u bps. To keep both channels, raise -b to %u (a faster "
                             "mode, -m/-f, may be needed to carry it).\n", opus_bps, need, need);
        else
            cli::say(stderr, "Warning: at %u bps this stereo input is sent as mono; stereo "
                             "needs %u bps. To keep both channels, pick a faster mode with "
                             "-m/-f, for example -m qam64.\n", opus_bps, need);
    }
    cli::AudioSender sender(oc, plan);
    service.streams[0].form     = cli::serviceFormOf(plan.form);
    service.streams[0].voice    = so.voice;
    service.streams[0].frame_ms = cli::kCliFrameMs;
    if (!tx.setDescriptor(service)) {
        cli::say(stderr, "Error: the stream cannot be described to a listener.\n");
        return 1;
    }
    const size_t opus_frame_samples = oc.frameSamplesTotal();
    if (!headless && plan.layered) {
        if (plan.form == StereoForm::MidSide)
            cli::say(stderr, "Mid at %u bps on the strong layer, Side at %u bps on the weak "
                     "one.\n", plan.bps, plan.side_bps);
        else
            cli::say(stderr, "%s at %u bps on the strong layer.\n",
                     cli::stereoFormName(plan.form), plan.bps);
    }

    // Up-convert real passband at center_hz
    IQUpconverter upconv(sample_rate, center_hz);

    FILE* fout = std::fopen(out_path.c_str(), "wb");
    if (!fout) {
        cli::say(stderr, "Error: cannot create %s: %s\n", out_path.c_str(), std::strerror(errno));
        return 3;
    }

    // Abandon the run, leaving no truncated .raw behind for a script to
    // mistake for a good encode.
    auto abort_run = [&](int code) {
        std::fclose(fout);
        std::remove(out_path.c_str());
        return code;
    };

    bool io_error = false;
    uint32_t packets = 0;
    size_t last_packet_bytes = 0;
    bool capacity_error = false, opus_error = false;

    // Emit one frame (with its preamble when due) to the file.
    uint64_t air_samples = 0;
    auto write_frame = [&]() -> bool {
        ComplexBuf bb;
        tx.emitFrame(bb);
        std::vector<float> passband;
        upconv.upconvert(bb, passband);
        air_samples += passband.size();
        if (std::fwrite(passband.data(), sizeof(float), passband.size(), fout)
            != passband.size()) {
            io_error = true;
            return false;
        }
        return true;
    };

    // Encode one Opus frame worth of PCM (already zero-padded to a whole
    // frame by the caller), queue it, and send every frame that is due. In one
    // layer a frame is due when the queue fills it. A layered mode goes at the
    // program's own pace, so that a Side stays within the receiver's hold of
    // its Mid.
    auto encode_one = [&](const float* samples) -> bool {
        const cli::AudioSender::Result r = sender.send(tx, samples);
        last_packet_bytes = sender.lastBytes();
        if (r != cli::AudioSender::Result::Sent) {
            (r == cli::AudioSender::Result::OpusFailed ? opus_error : capacity_error) = true;
            return false;
        }
        packets += static_cast<uint32_t>(sender.sent().size());
        const auto due = [&]() {
            if (!plan.layered) return tx.queuedBytes() >= tx.framePayloadBytes();
            return sender.audioSeconds() * static_cast<double>(sample_rate) >=
                   static_cast<double>(air_samples + tx.nextFrameSamples());
        };
        while (due())
            if (!write_frame()) return false;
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
    // What is still queued goes out, and then as many frames as the last
    // codeword needs to leave the interleaver. A receiver also needs some
    // frames to tune in, so a very short input is filled up to that. Silence
    // ends the file.
    if (!io_error && !capacity_error && !opus_error) {
        while (tx.queuedBytes() > 0 || tx.framesUntilSent() > 0 ||
               (plan.layered && (tx.queuedBytes(1) > 0 || tx.framesUntilSent(1) > 0)) ||
               tx.stats().frames < kMinFileFrames)
            if (!write_frame()) break;
        const std::vector<float> silence(cli::cliTailSamples(cfg), 0.f);
        if (!io_error &&
            std::fwrite(silence.data(), sizeof(float), silence.size(), fout) != silence.size())
            io_error = true;
    }

    if (opus_error) {
        cli::say(stderr, "Error: Opus encode failed at packet %u.\n", packets);
        return abort_run(4);
    }
    if (capacity_error) {
        cli::say(stderr, "Error: the link refused an Opus packet of %zu bytes.\n",
                     last_packet_bytes);
        return abort_run(4);
    }
    if (io_error) {
        cli::say(stderr, "Error: short write to %s (disk full or device "
                     "removed?)\n", out_path.c_str());
        return abort_run(5);
    }
    if (std::fclose(fout) != 0) {
        cli::say(stderr, "Error: closing %s failed; the output may be "
                     "incomplete.\n", out_path.c_str());
        std::remove(out_path.c_str());
        return 5;
    }
    if (packets == 0) {
        cli::say(stderr, "Error: input holds no audio to encode.\n");
        std::remove(out_path.c_str());
        return 2;
    }
    if (!headless) {
        const CarrierTxStats& st = tx.stats();
        cli::say(stderr, "Encoded %u Opus packets in %llu frames (%llu "
                     "preambles, %s, %s) -> %s",
                     packets, static_cast<unsigned long long>(st.frames),
                     static_cast<unsigned long long>(st.preambles),
                     mode_name.c_str(), cli::stereoFormName(plan.form), out_path.c_str());
        if (padded_samples > 0)
            cli::say(stderr, " (last audio frame zero-padded by %zu samples)",
                         padded_samples);
        cli::say(stderr, "\n");
    }
    return 0;
}

// The DSP and codec constructors throw std::invalid_argument on a
// configuration they cannot honor (an allocation that does not fit, a band
// that folds over Nyquist, a frame too short for the mode). Report it and
// fail rather than letting the exception reach std::terminate with no
// message.
int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::bad_alloc&) {
        cli::say(stderr, "Error: not enough memory. gw_encode holds the whole input "
                 "file in memory; use a shorter file.\n");
        return 2;
    } catch (const std::exception& e) {
        cli::say(stderr, "Error: %s\n", e.what());
        return 1;
    }
}
