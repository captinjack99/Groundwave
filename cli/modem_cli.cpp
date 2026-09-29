/**
 * @file modem_cli.cpp
 * @brief CLI: live soundcard modem with virtual-cable loopback support.
 *
 * Modes:
 *   internal — software loopback (no audio hardware), TX feeds RX in memory.
 *   tx       — modulate test tone, push to playback device.
 *   rx       — capture from input device, demodulate, decode.
 *   vcable   — full TX→audio-out→audio-in→RX loop using HW devices. Wire
 *              your virtual cable's "playback" to its "recording" mate
 *              (e.g. VB-Audio CABLE Output → CABLE Input). Then pick the
 *              cable as both playback and capture device with --pb / --cap.
 *
 * Examples:
 *   List devices:
 *     gw_modem --list
 *   Software loopback BER test (no hardware):
 *     gw_modem --mode internal -d 10 -m qpsk
 *   Virtual cable end-to-end:
 *     gw_modem --mode vcable --pb 5 --cap 3 -d 30 -m qam16
 */
#include "types.hpp"
#include "soundcard_modem.hpp"
#include "ofdm.hpp"
#include "frame.hpp"
#include "ldpc.hpp"
#include "interleaver.hpp"
#include "opus_codec.hpp"
#include "snr_calculator.hpp"   // modulationName / fecRateName

#ifdef GW_ENABLE_AUDIO
#include "hw_audio.hpp"
#endif

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <atomic>
#include <cmath>      // M_PI, std::sin (not transitive under libc++)
#include <algorithm>  // std::min
#include <csignal>    // std::signal, SIGINT
#include <map>
#include <vector>

using namespace gw;

/// Set from the Ctrl-C handler; the run loop polls it so the normal exit
/// path runs (audio streams stopped, summary printed) instead of the process
/// being torn down while the miniaudio callbacks still reference the modem's
/// ring buffers. Signal handlers may only touch a volatile sig_atomic_t.
namespace { volatile std::sig_atomic_t g_interrupted = 0; }

extern "C" void gwOnInterrupt(int) { g_interrupted = 1; }

namespace {

void usage() {
    std::fprintf(stderr,
        "gw_modem [--mode internal|tx|rx|vcable] [options]\n"
        "  --list             List available audio devices and exit\n"
        "  --mode <mode>      internal | tx | rx | vcable  (default: internal)\n"
        "  --pb <id>          Playback device index (HW modes)\n"
        "  --cap <id>         Capture  device index (HW modes)\n"
        "  -d N               Duration in seconds (default 10)\n"
        "  -c freq            Center freq Hz (default 12000)\n"
        "  -s sr              RF sample rate Hz, 8000..768000 (default 48000).\n"
        "                     The Opus payload always runs at 48 kHz and is\n"
        "                     independent of this rate.\n"
        "  -F fft             FFT size (default 256)\n"
        "  -m mod             bpsk|qpsk|qam16|qam64|qam256|qam1024|qam4096\n"
        "  -f fec             1/4 1/3 2/5 1/2 3/5 2/3 3/4 4/5 5/6 8/9 9/10 (default 1/2)\n"
        "  --bw hz            Occupied signal bandwidth (default: auto-fit to\n"
        "                     80%% of the passband around the center freq)\n"
        "  --tone hz          TX test-tone frequency (default 1000)\n"
        "  --no-mmse          Local pilot interpolation only (default: the\n"
        "                     Wiener estimator, chosen per preamble against it)\n"
        "  --snr db           Add AWGN to internal loopback (default: clean);\n"
        "                     per-sample SNR over the real passband, not Es/N0\n"
        "  --slip n           Internal mode: drop n received samples once, a\n"
        "                     third of the way through the run (a clock slip),\n"
        "                     to exercise loss of lock and re-acquisition\n"
        "Ctrl-C stops the run cleanly and still prints the summary.\n");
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

/// Strict option-value parsing: "-F abc" must be an error, not FFT size 0.
bool parseU32(const std::string& s, uint32_t& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    const unsigned long v = std::strtoul(s.c_str(), &end, 10);
    if (end == s.c_str() || *end != '\0') return false;
    if (v > 0xFFFFFFFFul) return false;
    out = static_cast<uint32_t>(v);
    return true;
}

bool parseInt(const std::string& s, int& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    const long v = std::strtol(s.c_str(), &end, 10);
    if (end == s.c_str() || *end != '\0') return false;
    if (v < -2147483647L || v > 2147483647L) return false;
    out = static_cast<int>(v);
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

void listDevices() {
#ifdef GW_ENABLE_AUDIO
    HWAudioDevice dev;
    if (!dev.init()) {
        std::fprintf(stderr, "Failed to init audio context\n");
        return;
    }
    std::printf("\nPlayback devices (use with --pb):\n");
    for (size_t i = 0; i < dev.playbackDevices().size(); ++i) {
        const auto& d = dev.playbackDevices()[i];
        std::printf("  [%zu] %s%s\n", i, d.name.c_str(),
                    d.is_default ? " (default)" : "");
    }
    std::printf("\nCapture devices (use with --cap):\n");
    for (size_t i = 0; i < dev.captureDevices().size(); ++i) {
        const auto& d = dev.captureDevices()[i];
        std::printf("  [%zu] %s%s\n", i, d.name.c_str(),
                    d.is_default ? " (default)" : "");
    }
    std::printf("\nFor a virtual-cable test, install VB-CABLE (Windows) or\n"
                "create a 'pcm.loopback' alsa-loopback device (Linux), then\n"
                "use the same cable as both pb and cap.\n");
#else
    std::fprintf(stderr,
        "Hardware audio support not built in.\n"
        "Re-configure with -DGW_ENABLE_AUDIO=ON.\n");
#endif
}

// Generate a steady test tone on the TX side (mono float)
void fillTone(float* pcm, size_t n, float freq_hz, float fs, float& phase) {
    const float two_pi = 2.f * static_cast<float>(M_PI);
    const float dphi = two_pi * freq_hz / fs;
    for (size_t i = 0; i < n; ++i) {
        pcm[i] = 0.5f * std::sin(phase);
        phase += dphi;
        if (phase > two_pi) phase -= two_pi;
    }
}

} // anonymous

static int run(int argc, char** argv) {
    std::string mode = "internal";
    int duration_sec = 10;
    uint32_t sample_rate = 48000;
    float    center_hz   = 12000.f;
    uint32_t fft_size    = 256;
    Modulation mod  = Modulation::QPSK;
    FECRate    fec  = FECRate::Rate_1_2;
    int  pb_dev   = -1;
    int  cap_dev  = -1;
    float tone_hz = 1000.f;
    // Negative SNRs are legitimate test points (BPSK 1/4 closes below
    // 0 dB), so "off" needs a separate flag rather than a -1 sentinel.
    bool  awgn_enabled = false;
    float awgn_snr_db  = 0.f;
    float signal_bw_hz = 0.f;   // 0 = auto-fit to the passband
    int   slip_samples = 0;     // --slip: samples dropped once (internal mode)
    bool list_only = false;
    bool use_mmse = true;       // Wiener channel estimation, as the GUI engine

    // Every token must be recognised and every value-taking option must have
    // its value: a silently-dropped flag configures a different link than the
    // operator asked for and the run's statistics then describe nothing.
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") { usage(); return 0; }
        if (a == "--list") { list_only = true; continue; }
        if (a == "--no-mmse") { use_mmse = false; continue; }

        const bool takes_value =
            (a == "--mode" || a == "--pb" || a == "--cap" || a == "--bw" ||
             a == "--tone" || a == "--snr" || a == "--slip" || a == "-d" || a == "-c" ||
             a == "-s" || a == "-F" || a == "-m" || a == "-f");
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
        if      (a == "--mode") mode = v;
        else if (a == "--pb")   ok = parseInt(v, pb_dev);
        else if (a == "--cap")  ok = parseInt(v, cap_dev);
        // An explicit --bw must be a positive bandwidth; 0 is reserved for
        // "auto" and is only the default, never something a user types.
        else if (a == "--bw")   ok = parseFloat(v, signal_bw_hz) && signal_bw_hz > 0.f;
        else if (a == "--tone") ok = parseFloat(v, tone_hz) && tone_hz > 0.f &&
                                     tone_hz < 24000.f;   // below the 48 kHz Nyquist
        else if (a == "--snr")  {
            ok = parseFloat(v, awgn_snr_db) && std::isfinite(awgn_snr_db);
            awgn_enabled = ok;
        }
        else if (a == "--slip") ok = parseInt(v, slip_samples) && slip_samples > 0;
        else if (a == "-d")     ok = parseInt(v, duration_sec);
        else if (a == "-c")     ok = parseFloat(v, center_hz);
        else if (a == "-s")     ok = parseU32(v, sample_rate);
        else if (a == "-F")     ok = parseU32(v, fft_size);
        else if (a == "-m") {
            mod = parseMod(v, ok);
            if (!ok) { std::fprintf(stderr, "Error: unknown modulation '%s'\n", v.c_str()); return 1; }
        }
        else if (a == "-f") {
            fec = parseFec(v, ok);
            if (!ok) { std::fprintf(stderr, "Error: unknown FEC rate '%s'\n", v.c_str()); return 1; }
        }
        if (!ok) {
            std::fprintf(stderr, "Error: '%s' is not a valid value for %s.\n",
                         v.c_str(), a.c_str());
            return 1;
        }
    }

    if (list_only) {
        listDevices();
        return 0;
    }

    // Validate the mode before doing anything: an unknown mode otherwise
    // falls through every branch and prints a bogus "RX OK 0 (0.0%)".
    if (mode != "internal" && mode != "tx" && mode != "rx" && mode != "vcable") {
        std::fprintf(stderr, "Error: unknown --mode '%s' "
                     "(expected internal|tx|rx|vcable)\n", mode.c_str());
        usage();
        return 1;
    }
    // The DSP / Opus constructors throw on invalid params (uncaught ->
    // terminate). The Opus payload runs at its own fixed 48 kHz rate, so the
    // RF sample rate is free across the whole soundcard range -- the two were
    // wrongly coupled, which rejected exactly the 96/192 kHz rates an FM
    // composite or a wideband SDR link needs.
    if (!(fft_size >= 64 && fft_size <= 16384 && (fft_size & (fft_size - 1)) == 0)) {
        std::fprintf(stderr, "Error: FFT size %u must be a power of two in [64, 16384].\n",
                     fft_size);
        return 1;
    }
    if (sample_rate < 8000 || sample_rate > 768000) {
        std::fprintf(stderr, "Error: RF sample rate %u Hz out of range "
                     "[8000, 768000].\n", sample_rate);
        return 1;
    }
    if (slip_samples > 0 && mode != "internal") {
        std::fprintf(stderr, "Error: --slip applies to --mode internal only.\n");
        return 1;
    }
    if (duration_sec <= 0) {
        std::fprintf(stderr, "Error: duration %d s must be positive.\n", duration_sec);
        return 1;
    }

    // Occupied bandwidth must fit inside (0, Nyquist) around the center
    // frequency, and the OFDM allocation must be told about it
    // (target_bw_hz) so the active subcarriers stay inside the up/down-
    // converter LPFs. This mirrors the contract the GUI engine honors
    // (audio_engine sets ofdm.target_bw_hz = modem.signal_bw); without it
    // the default 5%-per-side guards span far more than the passband and
    // the loopback LPF destroys the signal — 0% decode on a clean channel.
    const float nyquist = static_cast<float>(sample_rate) / 2.f;
    if (!(center_hz > 0.f && center_hz < nyquist)) {
        std::fprintf(stderr, "Error: center freq %.0f Hz must be inside "
                     "(0, %.0f) at this sample rate.\n",
                     static_cast<double>(center_hz),
                     static_cast<double>(nyquist));
        return 1;
    }
    if (signal_bw_hz <= 0.f) {   // auto: 80% of the symmetric fit
        signal_bw_hz = 2.f * 0.8f * std::min(center_hz, nyquist - center_hz);
    }
    if (center_hz - signal_bw_hz * 0.5f <= 0.f ||
        center_hz + signal_bw_hz * 0.5f >= nyquist) {
        std::fprintf(stderr, "Error: bandwidth %.0f Hz does not fit in "
                     "(0, %.0f) around center %.0f Hz.\n",
                     static_cast<double>(signal_bw_hz),
                     static_cast<double>(nyquist),
                     static_cast<double>(center_hz));
        return 1;
    }

    OFDMParams ofdm;
    ofdm.fft_size    = static_cast<uint16_t>(fft_size);
    ofdm.modulation  = mod;
    ofdm.sample_rate = sample_rate;
    ofdm.target_bw_hz = signal_bw_hz;

    ModemConfig mcfg;
    mcfg.sample_rate = sample_rate;
    mcfg.center_freq = center_hz;
    mcfg.signal_bw   = signal_bw_hz;
    mcfg.loopback    = (mode == "internal");

    SoundcardModem modem(mcfg, ofdm);

    LDPCEncoder ldpc(fec, LDPCBlockSize::Short);
    LDPCDecoder ldpc_dec(fec, LDPCBlockSize::Short, 50);
    BitInterleaver inter(ldpc.codewordBits());

    // The frame occupies exactly payloadBytes() = floor(k/8) bytes of the
    // LDPC info block, so build() emits payloadBytes() bytes and FrameParser
    // finds the CRC where the builder put it. The hardcoded 32 that used to
    // stand here (against a real FRAME_OVERHEAD of 24) left eight stray bytes
    // after the CRC, and every conformant receiver rejected the result.
    const size_t payload_bytes = ldpc.payloadBytes();
    const size_t payload_cap = payload_bytes > constants::FRAME_OVERHEAD
                               ? payload_bytes - constants::FRAME_OVERHEAD : 0;

    // Opus is pinned at 48 kHz: it accepts only 8/12/16/24/48 kHz, and the
    // audio rate has nothing to do with the RF sample rate.
    constexpr uint32_t kOpusRate = 48000;
    OpusConfig oc;
    oc.sample_rate = kOpusRate;
    oc.channels = 1;
    oc.frame_ms = 20.f;
    // One Opus packet per LDPC frame, into a fixed-size container: CBR so the
    // packet size is the size the capacity arithmetic predicts, and the
    // bitrate fitted to whatever the selected modcod's frame can carry (a
    // strong FEC rate leaves less room than the nominal 24 kbps needs).
    oc.vbr = false;
    oc.content = OpusContentType::Music;
    oc.inband_fec = false;   // LBRR does not exist outside SILK
    const size_t max_pkt_bytes =
        payload_cap > PACKET_HEADER_BYTES ? payload_cap - PACKET_HEADER_BYTES : 0;
    const uint32_t fitted_bps = static_cast<uint32_t>(
        (static_cast<double>(max_pkt_bytes) * 8.0) / (oc.frame_ms / 1000.0));
    if (fitted_bps < 6000) {
        std::fprintf(stderr,
            "Error: the frame at %s %s carries only %zu payload bytes, too "
            "little for Opus at its 6000 bps minimum (needs %zu bytes per "
            "%.0f ms frame plus a %zu-byte packet header).\n"
            "       Use a weaker-protection -f (higher rate) or a larger FFT.\n",
            modulationName(mod), fecRateName(fec), payload_cap,
            static_cast<size_t>(6000.0 * (oc.frame_ms / 1000.0) / 8.0),
            static_cast<double>(oc.frame_ms), PACKET_HEADER_BYTES);
        return 1;
    }
    oc.bitrate = std::min<uint32_t>(24000u, fitted_bps);
    OpusAudioEncoder opus_enc(oc);

    OFDMModulator ofdm_mod(ofdm);
    OFDMDemodulator ofdm_demod(ofdm);
    if (use_mmse) ofdm_demod.enableMMSE();
    // Fine timing keeps the FFT window at the CP centre as the two clocks
    // drift (the RX loop below applies takeTimingCorrection()).
    ofdm_demod.enableFineTiming();
    OFDMSynchronizer ofdm_sync(ofdm);

    // Hardware audio: needed for tx, rx, vcable modes
#ifdef GW_ENABLE_AUDIO
    HWAudioDevice hw;
    bool hw_started = false;
    if (mode == "tx" || mode == "rx" || mode == "vcable") {
        if (!hw.init()) {
            std::fprintf(stderr, "Failed to init audio (run with --list)\n");
            return 1;
        }
        HWAudioConfig hcfg;
        hcfg.sample_rate     = sample_rate;
        hcfg.buffer_frames   = 1024;
        hcfg.playback_device = pb_dev;
        hcfg.capture_device  = cap_dev;
        if (!hw.start(modem.txRing(), modem.rxRing(), hcfg)) {
            std::fprintf(stderr, "Failed to start audio device\n");
            return 1;
        }
        hw_started = true;
        std::fprintf(stderr,
            "HW audio: pb=%s cap=%s @ %u Hz, buffer=%u frames\n",
            pb_dev < 0 ? "default" : std::to_string(pb_dev).c_str(),
            cap_dev < 0 ? "default" : std::to_string(cap_dev).c_str(),
            sample_rate, hcfg.buffer_frames);
    }
#else
    if (mode != "internal") {
        std::fprintf(stderr,
            "Mode '%s' requires hardware audio. Re-build with -DGW_ENABLE_AUDIO=ON.\n",
            mode.c_str());
        return 1;
    }
#endif

    std::fprintf(stderr,
        "Groundwave modem CLI\n"
        "  mode      : %s\n"
        "  duration  : %d s\n"
        "  modulation: %s\n"
        "  fec       : %s\n"
        "  fft size  : %u\n"
        "  center    : %.0f Hz @ %u Hz RF sample rate\n"
        "  bandwidth : %.0f Hz declared, %.0f Hz occupied by the carriers\n"
        "  filters   : TX %zu / RX %zu taps%s\n"
        "  audio     : Opus %u Hz mono, %.0f ms frames, %u bps CBR\n"
        "  frame     : %zu payload bytes per codeword\n",
        mode.c_str(), duration_sec, modulationName(mod), fecRateName(fec),
        fft_size, static_cast<double>(center_hz), sample_rate,
        static_cast<double>(signal_bw_hz), ofdm.occupiedBandwidthHz(),
        modem.filterPlan().txTaps(), modem.filterPlan().rxTaps(),
        modem.filterPlan().over_budget
            ? " (span exceeds its share of the cyclic prefix)" : "",
        kOpusRate, static_cast<double>(oc.frame_ms), oc.bitrate, payload_cap);

    // Ctrl-C must reach the normal exit path so the audio device is stopped
    // and the summary printed; the default action tears the process down
    // while the callbacks still reference the modem's rings. SIGTERM (a
    // service manager or `kill`) and, on Windows, Ctrl-Break take the same
    // path.
    std::signal(SIGINT, gwOnInterrupt);
    std::signal(SIGTERM, gwOnInterrupt);
#ifdef SIGBREAK
    std::signal(SIGBREAK, gwOnInterrupt);
#endif

    auto start = std::chrono::steady_clock::now();
    uint32_t frame_no = 0;
    uint64_t frames_tx = 0, frames_rx = 0;
    uint64_t frames_converged = 0, frames_crc_ok = 0, payload_match = 0;
    bool preamble_rx = false;
    // Framing shared with the GUI engine: a preamble before frame 0 and every
    // preamble_interval-th frame after it, so a receiver that loses the
    // stream (a clock slip on a virtual cable, a dropout) can find it again.
    const uint32_t preamble_interval = FrameParams{}.preamble_interval;
    uint64_t rx_frame_count = 0;      // codewords since the acquiring preamble
    uint32_t rx_bad_run = 0;          // consecutive CRC failures while locked
    uint64_t reacquisitions = 0;
    // A lock is dropped after this many consecutive CRC failures (about
    // 0.6 s of air at QPSK 1/2 / FFT 256); a shorter fade keeps the lock.
    constexpr uint32_t kLossRun = 8;
    ComplexBuf rx_hist;               // consumed samples a retard can restore
    bool slip_done = false;
    bool interrupted = false;
    bool tx_capacity_error = false;
    bool tx_opus_error = false;
    size_t tx_capacity_pkt = 0;
    ComplexBuf rx_accum;
    float tone_phase = 0.f;
    const size_t frame_samples = oc.frameSamples();
    // Transmitted payloads, kept by frame number so the receiver can check
    // the recovered bytes rather than trusting the LDPC syndrome. Bounded so
    // a long run cannot grow it without limit.
    std::map<uint32_t, std::vector<uint8_t>> sent_payloads;
    constexpr size_t kSentHistory = 256;

    // Codeword geometry: ceil(codewordBits / bitsPerOFDMSymbol) whole OFDM
    // symbols (modulateBits leaves the unused carriers of the last one empty).
    const size_t sym_len     = ofdm.symbolLength();
    const size_t bps_per_sym = ofdm_mod.bitsPerOFDMSymbol();
    if (bps_per_sym == 0) {
        std::fprintf(stderr, "Error: degenerate OFDM configuration (no data "
                             "carriers).\n");
        return 1;
    }
    const size_t syms_per_cw = (ldpc.codewordBits() + bps_per_sym - 1) / bps_per_sym;
    const size_t cw_samples  = syms_per_cw * sym_len;
    // Hardware TX keeps at most this much queued ahead of the playback
    // device: one codeword plus 250 ms.
    const size_t tx_lead = cw_samples + sample_rate / 4;
    // Read enough per pass that the receiver drains the loopback at least as
    // fast as one codeword per pass is produced.
    const size_t rx_chunk = std::max<size_t>(sample_rate / 5, 2 * cw_samples);
    // Normalised long-preamble correlation a burst must reach before it is
    // taken as acquired. fineSync's own validity floor (0.25) is below what
    // idle capture noise reaches over a few thousand lags (0.28-0.29
    // measured on a silent virtual cable, which then "acquired" and decoded
    // nothing); a real preamble measured 0.93-0.998 on the same cable.
    constexpr float kMinAcquireMetric = 0.45f;
    std::fprintf(stderr, "  codeword  : %zu OFDM symbols, %.1f ms on air\n",
                 syms_per_cw,
                 1000.0 * static_cast<double>(cw_samples)
                        / static_cast<double>(sample_rate));

    while (true) {
        if (g_interrupted) { interrupted = true; break; }
        auto elapsed_s = std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::steady_clock::now() - start).count();
        if (elapsed_s >= duration_sec) break;

        // ---- TX path (all modes except pure rx) ----
        // One codeword: tone -> Opus -> frame -> LDPC -> interleave -> OFDM.
        auto sendFrame = [&]() -> bool {
            std::vector<float> pcm(frame_samples);
            fillTone(pcm.data(), pcm.size(), tone_hz,
                     static_cast<float>(kOpusRate), tone_phase);

            std::vector<uint8_t> opus_pkt;
            if (!opus_enc.encode(pcm.data(), opus_pkt)) {
                tx_opus_error = true;
                return false;
            }

            FrameBuilder fb(payload_cap);
            if (!fb.addPacket(0, opus_pkt.data(), opus_pkt.size())) {
                tx_capacity_error = true;
                tx_capacity_pkt = opus_pkt.size();
                return false;
            }
            const uint32_t this_frame_no = frame_no;
            if (preamble_interval > 0 && this_frame_no % preamble_interval == 0)
                modem.transmit(ofdm_mod.generatePreamble());
            auto frame = fb.build(frame_no++, fec, mod);
            // The info block is infoBytes() = ceil(k/8); the frame fills the
            // first payloadBytes() and the (at most one) trailing byte is
            // padding the receiver never parses.
            frame.resize(ldpc.infoBytes(), 0);
            sent_payloads.emplace(this_frame_no, opus_pkt);
            while (sent_payloads.size() > kSentHistory)
                sent_payloads.erase(sent_payloads.begin());

            std::vector<uint8_t> cw(ldpc.codewordBytes(), 0);
            ldpc.encode(frame.data(), cw.data());
            std::vector<uint8_t> ileaved(cw.size(), 0);
            inter.interleave(cw.data(), ileaved.data());

            ComplexBuf bb;
            ofdm_mod.modulateBits(ileaved.data(), ldpc.codewordBits(), bb);
            modem.transmit(bb);
            frames_tx++;
            return true;
        };

        if (mode == "tx" || mode == "vcable" || mode == "internal") {
            bool tx_ok = true;
            if (mode == "internal") {
                tx_ok = sendFrame();
            } else {
                // Device-clocked: the playback callback drains the TX ring at
                // the sample rate, so top it up to a bounded lead instead of
                // producing one codeword per loop pass. A codeword usually
                // lasts longer than the 20 ms pass (78 ms for QPSK 1/2 at
                // FFT 256 / 48 kHz), so the free-running version overfilled
                // the 2 s ring within seconds and the writes were truncated.
                while (tx_ok && modem.txRing().available() + cw_samples <= tx_lead)
                    tx_ok = sendFrame();
            }
            if (!tx_ok) break;
        }

        // ---- Internal-loopback: inject AWGN if requested ----
        if (mode == "internal" && awgn_enabled) {
            modem.processLoopbackAWGN(awgn_snr_db, frame_no);
        }

        // ---- RX path ----
        if (mode == "rx" || mode == "vcable" || mode == "internal") {
            ComplexBuf rx = modem.receive(rx_chunk);
            // --slip: lose samples once, as a receiver clock slip or a
            // dropped capture block would, a third of the way through.
            if (slip_samples > 0 && !slip_done && !rx.empty() &&
                3 * elapsed_s >= duration_sec) {
                const size_t n = std::min(rx.size(), static_cast<size_t>(slip_samples));
                rx.erase(rx.begin(), rx.begin() + static_cast<ptrdiff_t>(n));
                slip_done = true;
            }
            if (!rx.empty()) {
                rx_accum.insert(rx_accum.end(), rx.begin(), rx.end());

                // Preamble acquisition. The received stream is NOT front-
                // aligned: the TX and RX converter filters add their group
                // delay (modem.filterPlan().groupDelay() samples, sized per
                // configuration), so the preamble sits an arbitrary-but-
                // fixed offset into the stream. Mirror
                // the engine's ACQUIRE path: cross-correlate against the known
                // Zadoff-Chu long-preamble body over the whole buffer
                // (fineSync wide scan), then back out the preamble start
                // (body - CP - short preamble) and hand processPreamble the
                // two long symbols at their true position.
                if (!preamble_rx) {
                    const size_t cp          = ofdm.cpLength();
                    const size_t short_total = 10 * (ofdm.fft_size / 4);
                    const size_t long_total  = 2 * sym_len;
                    const size_t need        = short_total + long_total;
                    // Search only the recent stretch: every pass adds at most
                    // rx_chunk samples, so a preamble that started earlier
                    // than this was already whole in an earlier search.
                    // Scanning an ever-growing idle buffer only raises the
                    // largest correlation noise can produce.
                    const size_t keep = need + 2 * rx_chunk;
                    if (rx_accum.size() > keep)
                        rx_accum.erase(rx_accum.begin(),
                            rx_accum.begin() + static_cast<ptrdiff_t>(rx_accum.size() - keep));
                    // A little slack beyond the nominal length so the wide
                    // scan window actually contains the delayed preamble.
                    SyncResult fr;
                    if (rx_accum.size() >= need + sym_len &&
                        ofdm_sync.fineSync(rx_accum,
                                           static_cast<int>(rx_accum.size() / 2),
                                           fr, rx_accum.size()) &&
                        fr.valid && fr.timing_metric >= kMinAcquireMetric) {
                        // fineSync reports the correlation peak, i.e. the
                        // CENTRE of the combined TX+RX filter response, so
                        // a window opened there cuts off the response's
                        // precursor: inter-symbol interference that is
                        // worst exactly when a symbol's energy bunches at
                        // its start (a mostly-zero frame mapped to one
                        // constellation point on many carriers). The
                        // ISI-free range for a response shorter than the
                        // CP is [peak - cp + spread/2, peak - spread/2];
                        // its middle, peak - cp/2, is the point the fine-
                        // timing loop also holds. Measured on the real-IF
                        // loop with half the payload bytes zero, 256-QAM
                        // EVM went from -26.5 to -68.7 dB at FFT 1024 /
                        // 19.2 kHz and from -27.5 to -52.1 dB at FFT 256.
                        const size_t backoff = cp / 2;
                        long ps = static_cast<long>(fr.timing_offset)
                                - static_cast<long>(cp)
                                - static_cast<long>(short_total)
                                - static_cast<long>(backoff);
                        if (ps < 0) {
                            // Preamble closer to the buffer front than the
                            // back-off: pad so the window keeps its place.
                            rx_accum.insert(rx_accum.begin(), static_cast<size_t>(-ps),
                                            ComplexSample(0.f, 0.f));
                            ps = 0;
                        }
                        const size_t pre_start = static_cast<size_t>(ps);
                        // A preamble still arriving is left for the next
                        // pass; forcing it to fit would take its channel
                        // estimate from the wrong samples.
                        if (pre_start + need <= rx_accum.size()) {
                            ComplexBuf longp(
                                rx_accum.begin() + static_cast<ptrdiff_t>(
                                    pre_start + short_total),
                                rx_accum.begin() + static_cast<ptrdiff_t>(
                                    pre_start + need));
                            if (ofdm_demod.processPreamble(longp)) {
                                preamble_rx = true;
                                rx_frame_count = 0;
                                rx_bad_run = 0;
                                rx_hist.clear();
                                // AGC is level control: freeze it once the
                                // burst is acquired, as the engine does, so
                                // block-wise gain steps do not modulate the
                                // payload the preamble estimate describes.
                                modem.agcLock(true);
                                rx_accum.erase(rx_accum.begin(),
                                    rx_accum.begin() + static_cast<ptrdiff_t>(
                                        pre_start + need));
                            }
                        }
                    }
                }

                if (preamble_rx) {
                    const size_t short_total = 10 * (ofdm.fft_size / 4);
                    const size_t pre_len     = short_total + 2 * sym_len;
                    // Consume `n` samples, keeping the most recent ones so a
                    // fine-timing retard can put them back.
                    auto consume = [&](size_t n) {
                        n = std::min(n, rx_accum.size());
                        rx_hist.insert(rx_hist.end(), rx_accum.begin(),
                                       rx_accum.begin() + static_cast<ptrdiff_t>(n));
                        if (rx_hist.size() > sym_len)
                            rx_hist.erase(rx_hist.begin(), rx_hist.begin() +
                                static_cast<ptrdiff_t>(rx_hist.size() - sym_len));
                        rx_accum.erase(rx_accum.begin(),
                                       rx_accum.begin() + static_cast<ptrdiff_t>(n));
                    };
                    while (preamble_rx) {
                        // Every preamble_interval-th frame is preceded by a
                        // preamble (frame 0's was consumed by acquisition):
                        // refresh the channel from it instead of decoding it
                        // as payload, keeping what the loops have learned.
                        const bool has_pre = preamble_interval > 0 &&
                            rx_frame_count > 0 &&
                            rx_frame_count % preamble_interval == 0;
                        const size_t need = (has_pre ? pre_len : 0) + cw_samples;
                        if (rx_accum.size() < need) break;
                        if (has_pre) {
                            ComplexBuf longp(
                                rx_accum.begin() + static_cast<ptrdiff_t>(short_total),
                                rx_accum.begin() + static_cast<ptrdiff_t>(pre_len));
                            ofdm_demod.processPreamble(longp, PreambleUse::Refresh);
                            consume(pre_len);
                        }
                        std::vector<float> all_llrs;
                        for (size_t b = 0;
                             b + sym_len <= cw_samples;
                             b += sym_len) {
                            ComplexBuf one(rx_accum.begin() + static_cast<ptrdiff_t>(b),
                                rx_accum.begin() + static_cast<ptrdiff_t>(b + sym_len));
                            std::vector<float> llrs;
                            ofdm_demod.demodulateSoft(one, llrs,
                                ofdm_demod.noiseVariance());
                            all_llrs.insert(all_llrs.end(),
                                llrs.begin(), llrs.end());
                        }
                        all_llrs.resize(ldpc.codewordBits(), 0.f);
                        std::vector<float> deint(all_llrs.size());
                        inter.deinterleave(all_llrs.data(), deint.data());
                        // decodePayload() hands back the payload whether
                        // or not the syndrome cleared; the frame CRC decides
                        // acceptance. Counting syndrome convergence as
                        // "OK" scored silence as a good frame, because the
                        // all-zero word is a valid codeword.
                        std::vector<uint8_t> info(payload_bytes, 0);
                        auto r = ldpc_dec.decodePayload(deint.data(),
                                                        info.data());
                        frames_rx++;
                        if (r.converged) frames_converged++;
                        ++rx_bad_run;    // cleared below if the CRC passes
                        ParsedFrame pf;
                        if (FrameParser::parse(info.data(), info.size(), pf)
                            && pf.crc_ok) {
                            frames_crc_ok++;
                            rx_bad_run = 0;
                            auto it = sent_payloads.find(pf.frame_number);
                            if (it != sent_payloads.end() &&
                                pf.packets.size() == 1 &&
                                pf.packets[0].data == it->second) {
                                payload_match++;
                            }
                        }
                        consume(cw_samples);
                        ++rx_frame_count;

                        // Keep the FFT window where the fine-timing loop
                        // wants it: positive = advance (drop samples),
                        // negative = retard (restore consumed ones).
                        const int corr = ofdm_demod.takeTimingCorrection();
                        if (corr > 0) {
                            consume(static_cast<size_t>(corr));
                        } else if (corr < 0) {
                            const size_t want = static_cast<size_t>(-corr);
                            const size_t h = std::min(want, rx_hist.size());
                            rx_accum.insert(rx_accum.begin(),
                                            rx_hist.end() - static_cast<ptrdiff_t>(h),
                                            rx_hist.end());
                            rx_hist.resize(rx_hist.size() - h);
                            if (h < want)
                                ofdm_demod.notifyWindowShift(static_cast<int>(want - h));
                        }

                        // Loss of lock: a run of CRC failures means the frame
                        // grid is gone (a slip, a dropout). Drop the lock and
                        // search for the next preamble instead of decoding
                        // misaligned samples for the rest of the run.
                        if (rx_bad_run >= kLossRun) {
                            preamble_rx = false;
                            modem.agcLock(false);
                            ++reacquisitions;
                            rx_bad_run = 0;
                        }
                    }
                }
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));

        // Status line
        if ((frames_tx & 7) == 0) {
            std::fprintf(stderr,
                "\r[%3llds] TX=%llu RX=%llu OK=%llu  SNR=%.1f dB  AGC=%.1f dB    ",
                static_cast<long long>(elapsed_s),
                static_cast<unsigned long long>(frames_tx),
                static_cast<unsigned long long>(frames_rx),
                static_cast<unsigned long long>(frames_crc_ok),
                static_cast<double>(ofdm_demod.snrEstimate()),
                static_cast<double>(modem.agcGainDB()));
            std::fflush(stderr);
        }
    }

#ifdef GW_ENABLE_AUDIO
    if (hw_started) hw.stop();
#endif

    if (interrupted)
        std::fprintf(stderr, "\nInterrupted before the requested %d s; "
                     "stopped cleanly.\n", duration_sec);

    if (tx_opus_error) {
        std::fprintf(stderr, "\nError: Opus encode failed at frame %u.\n",
                     frame_no);
        return 1;
    }
    if (tx_capacity_error) {
        std::fprintf(stderr,
            "\nError: Opus packet of %zu bytes (+%zu header) does not fit the "
            "%zu-byte LDPC payload at %s %s.\n"
            "       Use a weaker-protection -f (higher rate) or a larger FFT.\n",
            tx_capacity_pkt, PACKET_HEADER_BYTES, payload_cap,
            modulationName(mod), fecRateName(fec));
        return 1;
    }

    // "RX OK" is the frame CRC, the same test every conformant receiver
    // applies. LDPC convergence is reported separately as a decoder
    // diagnostic, and the payload check confirms the recovered Opus packet
    // is byte-identical to the one transmitted.
    auto pct = [&](uint64_t n) {
        return frames_rx > 0 ? 100.0 * static_cast<double>(n)
                                     / static_cast<double>(frames_rx)
                             : 0.0;
    };
    std::fprintf(stderr,
        "\n--- Summary ---\n"
        "  TX frames    : %llu\n"
        "  RX codewords : %llu\n"
        "  LDPC converged: %llu (%.1f%%)\n"
        "  RX OK (CRC)  : %llu (%.1f%%)\n",
        static_cast<unsigned long long>(frames_tx),
        static_cast<unsigned long long>(frames_rx),
        static_cast<unsigned long long>(frames_converged), pct(frames_converged),
        static_cast<unsigned long long>(frames_crc_ok), pct(frames_crc_ok));
    // Only a run that transmitted locally knows what was sent.
    if (mode == "rx")
        std::fprintf(stderr, "  Payload match: n/a (rx mode has no local transmitter)\n");
    else
        std::fprintf(stderr, "  Payload match: %llu (%.1f%%)\n",
                     static_cast<unsigned long long>(payload_match),
                     pct(payload_match));
    if (mode != "tx")
        std::fprintf(stderr, "  Lock losses  : %llu (each followed by a new preamble search)\n",
                     static_cast<unsigned long long>(reacquisitions));
    if (preamble_rx)
        std::fprintf(stderr, "  Final SNR    : %.1f dB\n",
                     static_cast<double>(ofdm_demod.snrEstimate()));
    else
        std::fprintf(stderr, "  Final SNR    : n/a (no preamble acquired)\n");
#ifdef GW_ENABLE_AUDIO
    // Dropped capture blocks or starved playback break the sample stream the
    // statistics above describe; report them rather than leave a reader to
    // guess why frames failed.
    if (hw_started)
        std::fprintf(stderr, "  Device xruns : capture overrun %llu frames, "
                     "playback underrun %llu frames\n",
                     static_cast<unsigned long long>(hw.captureOverrunFrames()),
                     static_cast<unsigned long long>(hw.playbackUnderrunFrames()));
#endif

    // 128 + SIGINT, the shell convention, so a script can tell a run cut
    // short from one that completed.
    return interrupted ? 130 : 0;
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
