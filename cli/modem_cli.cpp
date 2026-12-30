/**
 * @file modem_cli.cpp
 * @brief CLI: live soundcard modem with virtual-cable loopback support.
 *
 * Sends and receives through gw::CarrierTx / gw::CarrierRx, the same stream
 * as gw_encode and gw_decode: a test tone goes through Opus
 * into stream 0, and what comes back is checked against what was sent. The
 * receiver's lock logic (preamble search, frame counting, loss of lock) is
 * CarrierRx's; this program adds only the audio devices, the AGC lock on
 * acquisition, and the test impairments (--snr, --slip).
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
#include "cli_link.hpp"
#include "cli_service.hpp"
#include "cli_stereo.hpp"
#include "rx_status.hpp"
#include "cli_text.hpp"
#include "soundcard_modem.hpp"
#include "ofdm.hpp"
#include "carrier_link.hpp"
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
#include <deque>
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
    cli::say(stderr,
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
        "  --pilot-spacing n  a pilot every n carriers, 2 to 32 (default 8)\n"
        "  -m mod             bpsk|qpsk|qam16|qam64|qam256|qam1024|qam4096\n"
        "  -f fec             1/4 1/3 2/5 1/2 3/5 2/3 3/4 4/5 5/6 8/9 9/10 (default 1/2)\n"
        "                     Only pairs in the link mode table run; others are\n"
        "                     refused with the list. The Opus bitrate is fitted\n"
        "                     to what the mode carries (at most 24 kbps).\n"
        "  --bw hz           Occupied signal bandwidth (default: auto-fit to\n"
        "                     80%% of the passband around the center freq)\n"
        "  --tone hz          TX test-tone frequency (default 1000). With --stereo\n"
        "                     auto, opus, or ms, or with --layers, the program has two\n"
        "                     channels: this tone left, one half again as high right\n"
        "  --station name, --stream-name name\n"
        "                     Names a listener sees, at most 31 bytes of UTF-8 each.\n"
        "                     What is sent of the stream is printed at the end\n"
        "  --stream n         The received stream to decode, 0 to 6 (default: 0, or,\n"
        "                     where the station says it has none, the first one it\n"
        "                     announces and sends)\n"
        "  --no-mmse          Local pilot interpolation only (default: the\n"
        "                     Wiener estimator, chosen per preamble against it)\n"
        "  --no-pilot-search  The receiver tunes in at preambles alone (default:\n"
        "                     from the pilots as well, without waiting for one)\n"
        "  --snr db           Add AWGN to internal loopback (default: clean);\n"
        "                     per-sample SNR over the real passband, not Es/N0\n"
        "  --slip n           Internal mode: drop n received samples once, about a\n"
        "                     third of the way through the run, at the middle of\n"
        "                     a period of the plan's preamble grid (a clock slip).\n"
        "                     The receiver is not told and has to cope by itself.\n"
        "  --slip-notify      With --slip: also call notifySamplesLost() on the\n"
        "                     receiver, which then searches again\n"
        "  --min-accepted p   Exit 5 when fewer than p percent of the received\n"
        "                     codewords were accepted (default 100), of either\n"
        "                     layer when there are two\n"
        "  --max-lock-losses n  Exit 6 when the receiver lost lock more than n\n"
        "                     times (default 0)\n"
        "  --min-received p   Exit 7 when the receiver cut fewer than p percent of\n"
        "                     the frames this run transmitted (default 0; modes\n"
        "                     with a local transmitter)\n"
        "Exit status: 0 the run met its limits; 3 nothing decoded (no lock,\n"
        "or no accepted codeword); 5 too few codewords accepted; 6 too many lock\n"
        "losses; 7 too few of the transmitted frames received; 1 usage,\n"
        "configuration, audio device, or encoder error; 130 interrupted. A tx run\n"
        "has no receiver and exits 0 when it completes.\n"
        "Ctrl-C stops the run cleanly and still prints the summary.\n%s%s%s",
        cli::preambleOptionUsage(), cli::stereoOptionUsage(), cli::frameOptionUsage());
}

using cli::parseMod;
using cli::parseFec;

void listDevices() {
#ifdef GW_ENABLE_AUDIO
    HWAudioDevice dev;
    if (!dev.init()) {
        cli::say(stderr, "Failed to init audio context\n");
        return;
    }
    // Per device and direction: the rates the device takes in exclusive mode
    // at 1 and at 2 channels, and the mix format of the shared mode. Asking
    // opens no stream.
    auto ratesText = [](const std::vector<uint32_t>& v) {
        if (v.empty()) return std::string("none");
        std::string s;
        for (uint32_t r : v) s += (s.empty() ? "" : " ") + std::to_string(r);
        return s;
    };
    auto describe = [&](const AudioDeviceInfo& d, bool capture) {
        HWAudioConfig sel;
        sel.playback_channels = 2;
        sel.capture_channels = 2;
        if (capture) { sel.capture_device = static_cast<int>(d.id); sel.capture_name = d.name; sel.capture_raw_id = d.raw_id; }
        else         { sel.playback_device = static_cast<int>(d.id); sel.playback_name = d.name; sel.playback_raw_id = d.raw_id; }
        DeviceCaps caps;
        dev.queryCaps(sel, caps, capture ? CapsAsk::CaptureOnly : CapsAsk::PlaybackOnly);
        const DeviceDirectionCaps& dc = capture ? caps.capture : caps.playback;
        if (!dc.queried) {
            cli::say(stdout, "        not asked: %s\n", dc.error.empty() ? "the device was not found" : dc.error.c_str());
            return;
        }
        if (dc.exclusive_capable && dc.exclusive_refused) {
            cli::say(stdout, "        exclusive mode: %s\n", dc.error.c_str());
            cli::say(stdout, "        mix format (shared): %u Hz, %u channels\n", dc.mix_rate, dc.mix_channels);
        } else if (dc.exclusive_capable) {
            cli::say(stdout, "        exclusive, 1 channel: %s\n", ratesText(exclusiveRatesFor(dc, 1)).c_str());
            cli::say(stdout, "        exclusive, 2 channels: %s\n", ratesText(exclusiveRatesFor(dc, 2)).c_str());
            cli::say(stdout, "        mix format (shared): %u Hz, %u channels\n", dc.mix_rate, dc.mix_channels);
        } else {
            cli::say(stdout, "        native rates: %s\n", ratesText(dc.shared_rates).c_str());
        }
    };
    cli::say(stdout, "\nPlayback devices (use with --pb):\n");
    for (size_t i = 0; i < dev.playbackDevices().size(); ++i) {
        const auto& d = dev.playbackDevices()[i];
        cli::say(stdout, "  [%zu] %s%s\n", i, d.name.c_str(),
                    d.is_default ? " (default)" : "");
        describe(d, false);
    }
    cli::say(stdout, "\nCapture devices (use with --cap):\n");
    for (size_t i = 0; i < dev.captureDevices().size(); ++i) {
        const auto& d = dev.captureDevices()[i];
        cli::say(stdout, "  [%zu] %s%s\n", i, d.name.c_str(),
                    d.is_default ? " (default)" : "");
        describe(d, true);
    }
    cli::say(stdout, "\nFor a virtual-cable test, install VB-CABLE (Windows) or\n"
                "create a 'pcm.loopback' alsa-loopback device (Linux), then\n"
                "use the same cable as both pb and cap.\n");
#else
    cli::say(stderr,
        "Hardware audio support not built in.\n"
        "Re-configure with -DGW_ENABLE_AUDIO=ON.\n");
#endif
}

/** The lines about a coming mode change, and one for a change that has taken
 *  effect. Text only: nothing is put into the audio. */
class ChangeNotes {
public:
    void note(const CarrierTx& tx, const CarrierRx& rx) {
        ModemStats s;
        const PendingChange coming = rx.pendingChange();
        s.change_mode = coming.on ? coming.mode : heard_;
        s.change_now = !coming.on;
        // A change that stops being awaited without lock was not seen to happen.
        if (!coming.on && rx.state() != CarrierRxState::Locked) return;
        s.change_seconds = static_cast<float>(coming.seconds_left);
        if (coming.on ? coming.mode != heard_ : heard_ >= 0) say(modeChangeText(s));
        heard_ = coming.on ? coming.mode : -1;
        s.tx_change_mode = tx.pendingMode();
        s.tx_mode_now = tx.mode();
        s.tx_change_seconds = static_cast<float>(tx.secondsUntilModeChange());
        if (s.tx_change_mode != sent_) say(txChangeText(s));
        sent_ = s.tx_change_mode;
    }

private:
    static void say(const std::string& line) {
        if (!line.empty()) cli::say(stderr, "\n%s\n", line.c_str());
    }
    int heard_ = -1;   // the change the receiver is waiting for
    int sent_ = -1;    // the change the transmitter has scheduled
};

// Generate a steady test tone on the TX side into one channel of `channels`
// interleaved ones
void fillTone(float* pcm, size_t n, float freq_hz, float fs, float& phase,
              size_t channels = 1) {
    const float two_pi = 2.f * static_cast<float>(M_PI);
    const float dphi = two_pi * freq_hz / fs;
    for (size_t i = 0; i < n; ++i) {
        pcm[i * channels] = 0.5f * std::sin(phase);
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
    bool  slip_notify  = false; // --slip-notify: tell the receiver about it
    float min_accepted_pct = 100.f;   // --min-accepted: exit 5 below this share
    int   max_lock_losses  = 0;       // --max-lock-losses: exit 6 above this
    float min_received_pct = 0.f;     // --min-received: exit 7 below this share of TX frames
    bool list_only = false;
    bool use_mmse = true;       // Wiener channel estimation, as the GUI engine
    bool pilot_search = true;
    cli::FrameOptions fo;
    cli::StereoOptions so;
    cli::Listening station;
    ServiceDescriptor service;   // what is said of what is sent
    service.streams.resize(1);

    // Every token must be recognized and every value-taking option must have
    // its value: a silently-dropped flag configures a different link than the
    // operator asked for and the run's statistics then describe nothing.
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") { usage(); return 0; }
        if (a == "--list") { list_only = true; continue; }
        if (a == "--no-mmse") { use_mmse = false; continue; }
        if (a == "--no-pilot-search") { pilot_search = false; continue; }
        if (a == "--slip-notify") { slip_notify = true; continue; }

        const bool takes_value =
            (a == "--mode" || a == "--pb" || a == "--cap" || a == "--bw" ||
             a == "--tone" || a == "--snr" || a == "--slip" || a == "-d" || a == "-c" ||
             a == "-s" || a == "-F" || a == "-m" || a == "-f" ||
             a == "--min-accepted" || a == "--max-lock-losses" ||
             a == "--min-received" || a == "--stream" || cli::isServiceNameOption(a) ||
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
        if      (cli::isServiceNameOption(a)) cli::takeServiceName(a, v, service);
        else if (a == "--stream") {
            ok = cli::takeU32(a, v, station.stream, perr) && station.stream < kServiceMaxStreams;
            station.given = true;
        }
        else if (a == "--mode") mode = v;
        else if (a == "--pb")   ok = cli::takeInt(a, v, -1, pb_dev, perr);
        else if (a == "--cap")  ok = cli::takeInt(a, v, -1, cap_dev, perr);
        // An explicit --bw must be a positive bandwidth; 0 is reserved for
        // "auto" and is only the default, never something a user types.
        else if (a == "--bw")   ok = cli::takeFloat(a, v, 0.0, true, cli::kFloatMax,
                                                    signal_bw_hz, perr);
        else if (a == "--tone") ok = cli::takeFloat(a, v, 0.0, true, 24000.0, tone_hz, perr) &&
                                     tone_hz < 24000.f;   // below the 48 kHz Nyquist
        else if (a == "--snr")  {
            ok = cli::takeFloat(a, v, -cli::kFloatMax, false, cli::kFloatMax, awgn_snr_db, perr);
            awgn_enabled = ok;
        }
        else if (a == "--slip") ok = cli::takeInt(a, v, 1, slip_samples, perr);
        else if (a == "--min-accepted")
            ok = cli::takeFloat(a, v, 0.0, false, 100.0, min_accepted_pct, perr);
        else if (a == "--max-lock-losses")
            ok = cli::takeInt(a, v, 0, max_lock_losses, perr);
        else if (a == "--min-received")
            ok = cli::takeFloat(a, v, 0.0, false, 100.0, min_received_pct, perr);
        else if (a == "-d")     ok = cli::takeInt(a, v, 1, duration_sec, perr);
        else if (a == "-c")     ok = cli::takeFloat(a, v, 0.0, false, cli::kFloatMax, center_hz, perr);
        else if (a == "-s")     ok = cli::takeU32(a, v, sample_rate, perr);
        else if (a == "-F")     ok = cli::takeU32(a, v, fft_size, perr);
        else if (a == "-m") {
            mod = parseMod(v, ok); fo.mod_given = true;
            if (!ok) { cli::say(stderr, "Error: unknown modulation '%s'\n", v.c_str()); return 1; }
        }
        else if (a == "-f") {
            fec = parseFec(v, ok); fo.fec_given = true;
            if (!ok) { cli::say(stderr, "Error: unknown FEC rate '%s'\n", v.c_str()); return 1; }
        }
        if (!ok) {
            if (!perr.empty())
                cli::say(stderr, "Error: %s\n", perr.c_str());
            else
                cli::say(stderr, "Error: '%s' is not a valid value for %s.\n",
                             v.c_str(), a.c_str());
            return 1;
        }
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
    if (list_only) {
        listDevices();
        return 0;
    }

    // Validate the mode before doing anything: an unknown mode otherwise
    // falls through every branch and prints a bogus "RX OK 0 (0.0%)".
    if (mode != "internal" && mode != "tx" && mode != "rx" && mode != "vcable") {
        cli::say(stderr, "Error: unknown --mode '%s' "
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
        cli::say(stderr, "Error: FFT size %u must be a power of two in [64, 16384].\n",
                     fft_size);
        return 1;
    }
    if (sample_rate < 8000 || sample_rate > 768000) {
        cli::say(stderr, "Error: RF sample rate %u Hz out of range "
                     "[8000, 768000].\n", sample_rate);
        return 1;
    }
    if (slip_samples > 0 && mode != "internal") {
        cli::say(stderr, "Error: --slip applies to --mode internal only.\n");
        return 1;
    }
    if (slip_notify && slip_samples == 0) {
        cli::say(stderr, "Error: --slip-notify needs --slip.\n");
        return 1;
    }
    const int link_mode = cli::requireToolMode(fo, mod, fec);
    if (link_mode < 0) return 1;
    const std::string mode_name = cli::toolModeName(fo, mod, fec);
    if (duration_sec <= 0) {
        cli::say(stderr, "Error: duration %d s must be positive.\n", duration_sec);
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
        cli::say(stderr, "Error: center freq %.0f Hz must be inside "
                     "(0, %.0f) at this sample rate.\n",
                     static_cast<double>(center_hz),
                     static_cast<double>(nyquist));
        return 1;
    }
    if (signal_bw_hz <= 0.f) {   // auto: 80% of the symmetric fit
        signal_bw_hz = autoSignalBandwidthHz(sample_rate, center_hz);
    }
    if (center_hz - signal_bw_hz * 0.5f <= 0.f ||
        center_hz + signal_bw_hz * 0.5f >= nyquist) {
        cli::say(stderr, "Error: bandwidth %.0f Hz does not fit in "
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
    if (fo.pilot_spacing != 0) ofdm.pilot_spacing = static_cast<uint8_t>(fo.pilot_spacing);
    ofdm.target_bw_hz = signal_bw_hz;

    ModemConfig mcfg;
    mcfg.sample_rate = sample_rate;
    mcfg.center_freq = center_hz;
    mcfg.signal_bw   = signal_bw_hz;
    mcfg.loopback    = (mode == "internal");

    SoundcardModem modem(mcfg, ofdm);

    // The carrier: the stream gw_encode writes and gw_decode reads. Throws
    // (and main() reports) when the plan cannot carry the mode.
    CarrierLinkConfig ccfg = cli::makeCliStreamConfig(ofdm, link_mode, use_mmse, fo.declared, fo.frame);
    ccfg.search_without_preamble = pilot_search;
    const std::string mode_problem = carrierModeProblem(ccfg, static_cast<uint8_t>(link_mode));
    if (!mode_problem.empty()) {
        cli::say(stderr, "Error: %s\n", mode_problem.c_str());
        return 1;
    }
    CarrierTx ctx(ccfg);
    CarrierRx crx(ccfg);
    const size_t   frame_len = carrierFrameSamples(ccfg);
    const size_t   pre_len   = carrierPreambleSamples(ccfg);
    const uint32_t cadence   = ccfg.air.preamble_every_frames;   // P_pre of the plan
    const double   net_bps   = carrierNetBitrate(ccfg, static_cast<uint8_t>(link_mode));
    if (net_bps <= 0.0) {
        cli::say(stderr, "Error: %s carries nothing on this plan.\n", mode_name.c_str());
        return 1;
    }

    // Opus is pinned at 48 kHz: it accepts only 8/12/16/24/48 kHz, and the
    // audio rate has nothing to do with the RF sample rate.
    constexpr uint32_t kOpusRate = 48000;
    // The test program: one tone, or for stereo a different one on each side.
    const bool two_tones = so.choice != cli::StereoChoice::Mono &&
                           (so.choice_given || fo.layered_mode != 0);
    OpusConfig oc;
    oc.sample_rate = kOpusRate;
    oc.channels = two_tones ? 2 : 1;
    oc.frame_ms = cli::kCliFrameMs;
    // CBR so the packet size is the size the capacity arithmetic predicts,
    // and the bitrate fitted to what the selected mode carries (a strong FEC
    // rate leaves less room than the nominal 24 kbps needs).
    oc.vbr = false;
    oc.content = so.voice ? OpusContentType::Voice : OpusContentType::Music;
    oc.application = so.voice ? OpusApplication::VoIP : OpusApplication::Audio;
    oc.inband_fec = so.voice;   // LBRR does not exist outside SILK
    so.service_share = cli::serviceShare(ccfg, static_cast<uint8_t>(link_mode), service);
    const uint32_t fitted_bps = cli::fitOpusBps(net_bps * (1.0 - so.service_share));
    if (fo.layered_mode == 0 && fitted_bps < 6000) {
        cli::say(stderr,
            "Error: %s carries %.0f bit/s at -F %u, -s %u: too little for "
            "Opus at its 6000 bps minimum.\n"
            "       Use a weaker-protection -f (higher rate) or a larger FFT.\n",
            mode_name.c_str(), net_bps, fft_size, sample_rate);
        return 1;
    }
    cli::SendPlan plan;
    std::string plan_err;
    if (!cli::planSend(so, ccfg, static_cast<uint8_t>(link_mode), mode_name, oc.channels,
                       kOpusRate, fitted_bps, plan, plan_err)) {
        cli::say(stderr, "Error: %s\n", plan_err.c_str());
        return 1;
    }
    if (two_tones && plan.form == StereoForm::Mono)
        cli::say(stderr, "Warning: at %u bps this stereo program is sent as mono; stereo needs "
                         "%u bps: pick a faster mode with -m/-f.\n",
                 plan.bps, stereoNeededBps(so.voice, oc.frame_ms));
    cli::AudioSender sender(oc, plan);
    service.streams[0].form     = cli::serviceFormOf(plan.form);
    service.streams[0].voice    = so.voice;
    service.streams[0].frame_ms = cli::kCliFrameMs;
    if (!ctx.setDescriptor(service)) {
        cli::say(stderr, "Error: the stream cannot be described to a listener.\n");
        return 1;
    }
    std::vector<uint8_t> declared = fo.declared;
    declared.push_back(static_cast<uint8_t>(link_mode));
    cli::AudioReceiver audio(ccfg, std::any_of(declared.begin(), declared.end(), [](uint8_t m) {
        const LinkMode* lm = linkMode(m);
        return lm && lm->hierarchy != 0;
    }), false);
    std::vector<float> heard_pcm;
    std::vector<LinkPacket> batch;
    ChangeNotes changes;

    // Hardware audio: needed for tx, rx, vcable modes
#ifdef GW_ENABLE_AUDIO
    HWAudioDevice hw;
    bool hw_started = false;
    if (mode == "tx" || mode == "rx" || mode == "vcable") {
        if (!hw.init()) {
            cli::say(stderr, "Failed to init audio (run with --list)\n");
            return 1;
        }
        HWAudioConfig hcfg;
        hcfg.sample_rate     = sample_rate;
        hcfg.buffer_frames   = 1024;
        hcfg.playback_device = pb_dev;
        hcfg.capture_device  = cap_dev;
        if (!hw.start(modem.txRing(), modem.rxRing(), hcfg)) {
            cli::say(stderr, "Failed to start audio device\n");
            return 1;
        }
        hw_started = true;
        cli::say(stderr,
            "HW audio: pb=%s cap=%s @ %u Hz, buffer=%u frames\n",
            pb_dev < 0 ? "default" : std::to_string(pb_dev).c_str(),
            cap_dev < 0 ? "default" : std::to_string(cap_dev).c_str(),
            sample_rate, hcfg.buffer_frames);
    }
#else
    if (mode != "internal") {
        cli::say(stderr,
            "Mode '%s' requires hardware audio. Re-build with -DGW_ENABLE_AUDIO=ON.\n",
            mode.c_str());
        return 1;
    }
#endif

    const std::string preamble_text =
        ccfg.air.preambles == AirPreambles::Cadence ? "every " + std::to_string(cadence) + " frames"
        : ccfg.air.preambles == AirPreambles::Beacon ? "once per superframe"
                                                     : "at the start only";
    const BandEdges band = occupiedBandEdgesHz(ofdm);
    const std::string mode_text = plan.layered
        ? "layers    : " + mode_name
        : std::string("modulation: ") + modulationName(mod) + "\n  fec       : " + fecRateName(fec);
    std::string rate_text = std::to_string(plan.bps);
    if (plan.form == StereoForm::MidSide) rate_text += " + " + std::to_string(plan.side_bps);
    cli::say(stderr,
        "Groundwave modem CLI\n"
        "  mode      : %s\n"
        "  duration  : %d s\n"
        "  %s\n"
        "  fft size  : %u\n"
        "  center    : %.0f Hz @ %u Hz RF sample rate\n"
        "  bandwidth : %.0f Hz declared, %.0f Hz occupied by the carriers "
        "(%+.0f to %+.0f Hz from the center)\n"
        "  filters   : TX %zu / RX %zu taps%s\n"
        "  audio     : Opus %u Hz %s, %.0f ms frames, %s bps CBR\n"
        "  frame     : %zu symbols, %.1f ms; preamble %.1f ms %s\n"
        "  net rate  : %.0f bit/s in %s\n",
        mode.c_str(), duration_sec, mode_text.c_str(),
        fft_size, static_cast<double>(center_hz), sample_rate,
        static_cast<double>(signal_bw_hz), band.high_hz - band.low_hz,
        band.low_hz, band.high_hz,
        modem.filterPlan().txTaps(), modem.filterPlan().rxTaps(),
        modem.filterPlan().over_budget
            ? " (span exceeds its share of the cyclic prefix)" : "",
        kOpusRate,
        plan.form == StereoForm::OpusStereo ? "stereo" : cli::stereoFormName(plan.form),
        static_cast<double>(oc.frame_ms),
        rate_text.c_str(),
        static_cast<size_t>(ccfg.air.frame.symbols),
        1000.0 * static_cast<double>(frame_len) / static_cast<double>(sample_rate),
        1000.0 * static_cast<double>(pre_len) / static_cast<double>(sample_rate),
        preamble_text.c_str(), net_bps, mode_name.c_str());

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
    uint64_t frames_tx = 0, packets_tx = 0, packets_rx = 0, payload_match = 0;
    bool slip_done = false;
    bool interrupted = false;
    bool tx_opus_error = false;
    bool tx_push_error = false;
    bool agc_on = false;
    uint64_t passes = 0;
    float tone_phase = 0.f, right_phase = 0.f;
    const float right_hz = tone_hz * 1.5f < 24000.f ? tone_hz * 1.5f : tone_hz / 1.5f;
    const size_t opus_frame_samples = sender.frameSamples();
    // Transmitted Opus packets, oldest first, so the receiver can check the
    // recovered bytes rather than trust a CRC alone. Bounded so a long run
    // cannot grow it without limit. A received packet matches when it equals
    // a sent one later than the last match (order is kept; a lost packet is
    // simply skipped over).
    // Each layer has its own order of arrival.
    std::deque<std::vector<uint8_t>> sent[2];
    uint64_t sent_base[2] = {0, 0};   // index of sent[layer].front()
    uint64_t next_match[2] = {0, 0};  // first index a match may use
    constexpr size_t kSentHistory = 65536;   // covers the interleaver and the tune-in hold
    // Hardware TX keeps at most this much queued ahead of the playback
    // device: one frame with its preamble plus 250 ms.
    const size_t tx_lead = frame_len + pre_len + sample_rate / 4;
    // Read enough per pass that the receiver drains the loopback at least as
    // fast as one frame per pass is produced.
    const size_t rx_chunk = std::max<size_t>(sample_rate / 5, 2 * (frame_len + pre_len));
#ifdef GW_ENABLE_AUDIO
    auto last_underrun = hw_started ? hw.playbackUnderrunFrames() : 0;
#endif

    // One frame of the test program through Opus into stream 0.
    auto queueTone = [&]() -> bool {
        std::vector<float> pcm(opus_frame_samples * oc.channels);
        fillTone(pcm.data(), opus_frame_samples, tone_hz,
                 static_cast<float>(kOpusRate), tone_phase, oc.channels);
        if (oc.channels == 2)
            fillTone(pcm.data() + 1, opus_frame_samples, right_hz,
                     static_cast<float>(kOpusRate), right_phase, 2);
        const cli::AudioSender::Result r = sender.send(ctx, pcm.data());
        if (r != cli::AudioSender::Result::Sent) {
            (r == cli::AudioSender::Result::OpusFailed ? tx_opus_error : tx_push_error) = true;
            return false;
        }
        for (const cli::AudioSender::Packet& p : sender.sent()) {
            std::deque<std::vector<uint8_t>>& q = sent[p.layer];
            q.push_back(p.data);
            while (q.size() > kSentHistory) { q.pop_front(); ++sent_base[p.layer]; }
            ++packets_tx;
        }
        return true;
    };
    // One frame (with its preamble when due): packets are queued until they
    // fill what the frame takes, which is nothing for some frames of a robust
    // mode, then the frame is handed to the modem. A layered mode goes at the
    // program's own pace, so that a Side stays within the receiver's hold.
    uint64_t air_samples = 0;
    auto sendFrame = [&]() -> bool {
        if (plan.layered) {
            air_samples += ctx.nextFrameSamples();
            while (sender.audioSeconds() * static_cast<double>(sample_rate) <
                   static_cast<double>(air_samples))
                if (!queueTone()) return false;
        } else {
            while (ctx.queuedBytes() < ctx.framePayloadBytes())
                if (!queueTone()) return false;
        }
        ComplexBuf bb;
        ctx.emitFrame(bb);
        modem.transmit(bb);
        ++frames_tx;
        return true;
    };

    while (true) {
        if (g_interrupted) { interrupted = true; break; }
        auto elapsed_s = std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::steady_clock::now() - start).count();
        if (elapsed_s >= duration_sec) break;
        ++passes;

        // ---- TX path (all modes except pure rx) ----
        if (mode == "tx" || mode == "vcable" || mode == "internal") {
            bool tx_ok = true;
#ifdef GW_ENABLE_AUDIO
            // A playback underrun leaves a hole in what the far end hears:
            // the next frame must carry a preamble.
            if (hw_started) {
                const auto u = hw.playbackUnderrunFrames();
                if (u != last_underrun) { ctx.markDiscontinuity(); last_underrun = u; }
            }
#endif
            if (mode == "internal") {
                tx_ok = sendFrame();
            } else {
                // Device-clocked: the playback callback drains the TX ring at
                // the sample rate, so top it up to a bounded lead instead of
                // producing one frame per loop pass.
                while (tx_ok && modem.txRing().available() +
                                    ctx.nextFrameSamples() <= tx_lead)
                    tx_ok = sendFrame();
            }
            if (!tx_ok) break;
        }

        // ---- Internal-loopback: inject AWGN if requested ----
        if (mode == "internal" && awgn_enabled) {
            modem.processLoopbackAWGN(awgn_snr_db, static_cast<uint32_t>(frames_tx));
        }

        // ---- RX path ----
        if (mode == "rx" || mode == "vcable" || mode == "internal") {
            ComplexBuf rx = modem.receive(rx_chunk);
            // --slip: lose samples once, as a receiver clock slip or a
            // dropped capture block would, about a third of the way through
            // the run. The pass is chosen by frame count, not by the clock
            // alone: the first one after that point at which the receiver
            // has cut half a preamble period of frames, so the hole always
            // falls in the middle of a period and the outcome does not
            // depend on where the wall clock happened to land.
            if (slip_samples > 0 && !slip_done && !rx.empty() &&
                3 * elapsed_s >= duration_sec && crx.state() == CarrierRxState::Locked &&
                (cadence == 0 || crx.stats().frames % cadence >= cadence / 2)) {
                const size_t n = std::min(rx.size(), static_cast<size_t>(slip_samples));
                rx.erase(rx.begin(), rx.begin() + static_cast<ptrdiff_t>(n));
                slip_done = true;
                // Not told by default: the receiver has to cope by itself.
                if (slip_notify) crx.notifySamplesLost();
            }
            if (!rx.empty()) {
                crx.process(rx.data(), rx.size());
                // AGC is level control: hold it while the receiver tunes in
                // and while it is locked, so block-wise gain steps do not
                // modulate the samples its estimates come from.
                const bool hold = crx.gainShouldHold();
                if (hold != agc_on) { modem.agcLock(hold); agc_on = hold; }

                station.follow(crx);
                LinkPacket pkt;
                while (crx.pop(pkt)) {
                    if (!station.take(pkt.stream)) continue;
                    ++packets_rx;
                    const int layer = pkt.layer != 0 ? 1 : 0;
                    const uint64_t from = std::max(next_match[layer], sent_base[layer]);
                    for (uint64_t k = from; k < sent_base[layer] + sent[layer].size(); ++k) {
                        if (sent[layer][static_cast<size_t>(k - sent_base[layer])] == pkt.data) {
                            ++payload_match;
                            next_match[layer] = k + 1;
                            break;
                        }
                    }
                    batch.push_back(std::move(pkt));
                }
                audio.take(crx, station.stream, batch, heard_pcm);
                heard_pcm.clear();   // this tool plays nothing
                changes.note(ctx, crx);
                // The per-frame reports are not used here; drop them so they
                // do not pile up over a long run.
                (void)crx.takeFrames();
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));

        // Status line
        if ((passes & 7) == 0) {
            cli::say(stderr,
                "\r[%3llds] TX=%llu RX=%llu OK=%llu  SNR=%.1f dB  AGC=%.1f dB  %-26s",
                static_cast<long long>(elapsed_s),
                static_cast<unsigned long long>(frames_tx),
                static_cast<unsigned long long>(crx.stats().frames - crx.stats().frames_again),
                static_cast<unsigned long long>(crx.stats().codewords_ok),
                static_cast<double>(crx.snrDb()),
                static_cast<double>(modem.agcGainDB()),
                crx.state() == CarrierRxState::Acquiring ? "Acquiring..."
                    : streamHeardText(audio.decoder().image()).c_str());
            std::fflush(stderr);
        }
    }

#ifdef GW_ENABLE_AUDIO
    if (hw_started) hw.stop();
#endif

    if (interrupted)
        cli::say(stderr, "\nInterrupted before the requested %d s; "
                     "stopped cleanly.\n", duration_sec);

    if (tx_opus_error) {
        cli::say(stderr, "\nError: Opus encode failed at packet %llu.\n",
                     static_cast<unsigned long long>(packets_tx));
        return 1;
    }
    if (tx_push_error) {
        cli::say(stderr, "\nError: the link refused an Opus packet.\n");
        return 1;
    }

    // "RX OK" is the codeword CRC inside the frame decoder, the same test
    // every conformant receiver applies. The payload check confirms the
    // recovered Opus packets are byte-identical to the ones transmitted.
    // Frames that were cut again after the receiver found a mode change count once.
    CarrierRxStats st = crx.stats();
    st.frames    -= st.frames_again;
    st.codewords -= st.codewords_again;
    auto pct = [](uint64_t n, uint64_t of) {
        return of > 0 ? 100.0 * static_cast<double>(n) / static_cast<double>(of)
                      : 0.0;
    };
    cli::say(stderr,
        "\n--- Summary ---\n"
        "  TX frames    : %llu (%llu packets)\n"
        "  RX frames    : %llu\n"
        "  RX codewords : %llu\n"
        "  RX OK (CRC)  : %llu (%.1f%%)\n"
        "  RX packets   : %llu\n",
        static_cast<unsigned long long>(frames_tx),
        static_cast<unsigned long long>(packets_tx),
        static_cast<unsigned long long>(st.frames),
        static_cast<unsigned long long>(st.codewords),
        static_cast<unsigned long long>(st.codewords_ok),
        pct(st.codewords_ok, st.codewords),
        static_cast<unsigned long long>(packets_rx));
    const CarrierRxLayerStats& side = st.layer[1];
    const uint64_t side_codewords = side.codewords - side.again;
    if (side_codewords > 0)
        cli::say(stderr, "  Side's layer : %llu codewords, %llu OK (%.1f%%)\n",
                 static_cast<unsigned long long>(side_codewords),
                 static_cast<unsigned long long>(side.decoded), pct(side.decoded, side_codewords));
    // Only a run that transmitted locally knows what was sent.
    if (mode == "rx")
        cli::say(stderr, "  Payload match: n/a (rx mode has no local transmitter)\n");
    else
        cli::say(stderr, "  Payload match: %llu (%.1f%%)\n",
                     static_cast<unsigned long long>(payload_match),
                     pct(payload_match, packets_rx));
    if (mode != "tx") {
        audio.finish(heard_pcm);
        const std::string heard = streamHeardText(audio.decoder().image());
        cli::say(stderr, "  Audio heard  : %s\n", heard.empty() ? "nothing" : heard.c_str());
        station.report();
        const StereoTotals totals = audio.decoder().totals();
        if (totals.pairs > 0)
            cli::say(stderr, "  Mid and Side : %llu pairs, %llu Sides lost, %llu Sides late, "
                         "true Side %.0f %%\n",
                         static_cast<unsigned long long>(totals.pairs),
                         static_cast<unsigned long long>(totals.sides_lost),
                         static_cast<unsigned long long>(totals.sides_late),
                         100.0 * totals.side_share);
        cli::say(stderr, "  Acquisitions : %llu\n",
                     static_cast<unsigned long long>(st.acquisitions));
        cli::say(stderr, "  Lock losses  : %llu (each followed by a new preamble search)\n",
                     static_cast<unsigned long long>(st.locks_lost));
        if (st.samples_rejected == 1)
            cli::say(stderr, "  Warning      : 1 input sample was not a valid number (or was "
                         "impossibly large) and was ignored. Check the input device.\n");
        else if (st.samples_rejected > 1)
            cli::say(stderr, "  Warning      : %llu input samples were not valid numbers (or "
                         "were impossibly large) and were ignored. Check the input device.\n",
                         static_cast<unsigned long long>(st.samples_rejected));
        if (slip_samples > 0)
            cli::say(stderr, "  Slip         : %d samples dropped %s, receiver %s\n",
                         slip_samples, slip_done ? "once" : "never (the run ended first)",
                         slip_notify ? "notified" : "not told");
        if (crx.state() == CarrierRxState::Locked)
            cli::say(stderr, "  Final SNR    : %.1f dB\n",
                         static_cast<double>(crx.snrDb()));
        else
            cli::say(stderr, "  Final SNR    : n/a (not locked at the end)\n");
    }
#ifdef GW_ENABLE_AUDIO
    // Dropped capture blocks or starved playback break the sample stream the
    // statistics above describe; report them rather than leave a reader to
    // guess why frames failed.
    if (hw_started)
        cli::say(stderr, "  Device xruns : capture overrun %llu frames, "
                     "playback underrun %llu frames\n",
                     static_cast<unsigned long long>(hw.captureOverrunFrames()),
                     static_cast<unsigned long long>(hw.playbackUnderrunFrames()));
#endif

    // 128 + SIGINT, the shell convention, so a script can tell a run cut
    // short from one that completed. The statistics of a cut run are partial,
    // so they are not judged.
    if (interrupted) return 130;

    // A transmit-only run has no receiver to judge.
    if (mode == "tx") return 0;
    if (st.acquisitions == 0) {
        if (st.acq_attempts + st.air_attempts > 0)
            cli::say(stderr, "Error: %s was found, but the receiver did not tune in (exit status 3).\n",
                     pilot_search ? "a signal" : "a preamble");
        else
            cli::say(stderr, "Error: no %s was acquired (exit status 3).\n",
                     pilot_search ? "signal" : "preamble");
        return 3;
    }
    if (st.codewords_ok == 0) {
        cli::say(stderr, "Error: none of %llu codewords was accepted "
                     "(exit status 3).\n",
                     static_cast<unsigned long long>(st.codewords));
        return 3;
    }
    if (pct(st.codewords_ok, st.codewords) < static_cast<double>(min_accepted_pct)) {
        cli::say(stderr, "Error: %llu of %llu codewords failed; %.1f%% accepted "
                     "is below --min-accepted %.1f (exit status 5).\n",
                     static_cast<unsigned long long>(st.codewords - st.codewords_ok),
                     static_cast<unsigned long long>(st.codewords),
                     pct(st.codewords_ok, st.codewords),
                     static_cast<double>(min_accepted_pct));
        return 5;
    }
    if (side_codewords > 0 && pct(side.decoded, side_codewords) < static_cast<double>(min_accepted_pct)) {
        cli::say(stderr, "Error: %llu of %llu codewords of Side's layer failed; %.1f%% accepted "
                     "is below --min-accepted %.1f (exit status 5).\n",
                     static_cast<unsigned long long>(side.bad()),
                     static_cast<unsigned long long>(side_codewords), pct(side.decoded, side_codewords),
                     static_cast<double>(min_accepted_pct));
        return 5;
    }
    if (st.locks_lost > static_cast<uint64_t>(max_lock_losses)) {
        cli::say(stderr, "Error: %llu lock losses is above --max-lock-losses %d "
                     "(exit status 6).\n",
                     static_cast<unsigned long long>(st.locks_lost), max_lock_losses);
        return 6;
    }
    // Judged against what this run itself sent, so the limit holds on a loaded
    // machine where fewer frames fit in the same wall-clock time.
    if (mode != "rx" && min_received_pct > 0.f &&
        pct(st.frames, frames_tx) < static_cast<double>(min_received_pct)) {
        cli::say(stderr, "Error: %llu of %llu transmitted frames were received; "
                     "%.1f%% is below --min-received %.1f (exit status 7).\n",
                     static_cast<unsigned long long>(st.frames),
                     static_cast<unsigned long long>(frames_tx),
                     pct(st.frames, frames_tx),
                     static_cast<double>(min_received_pct));
        return 7;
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
    } catch (const std::exception& e) {
        cli::say(stderr, "Error: %s\n", e.what());
        return 1;
    }
}
