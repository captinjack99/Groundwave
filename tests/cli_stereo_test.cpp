/**
 * @file cli_stereo_test.cpp
 * @brief Stereo through the command-line tools: a two-channel program in
 *        one-layer and layered modes, a one-channel program left as it was,
 *        noise between the two layers, and the refusals.
 *
 * Usage (from ctest): cli_stereo_test <gw_encode> <gw_decode> <gw_modem> <work dir>
 * Exits non-zero if any assertion fails.
 */
#include "link_modes.hpp"
#include "types.hpp"
#include "opus_codec.hpp"
#include "speech_like.hpp"
#include "../cli/wav_io.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

using namespace gw;
namespace fs = std::filesystem;

namespace {

int g_failed = 0, g_checks = 0;
std::string g_log;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    std::printf("  FAIL: %s\n    last tool output: %s\n", what.c_str(), g_log.c_str());
}

std::string slurp(const std::string& p) {
    std::ifstream f(p, std::ios::binary);
    std::ostringstream s;
    s << f.rdbuf();
    return s.str();
}

std::string quote(const std::string& s) { return "\"" + s + "\""; }

/** Run `exe args`; its output goes to g_log. */
int run(const std::string& exe, const std::string& args) {
    const std::string line = quote(exe) + " " + args + " > run.log 2>&1";
#ifdef _WIN32
    const int rc = std::system(quote(line).c_str());
#else
    int rc = std::system(line.c_str());
    rc = (rc & 0xFF) ? -1 : (rc >> 8);
#endif
    g_log = slurp("run.log");
    return rc;
}

bool said(const std::string& what) { return g_log.find(what) != std::string::npos; }

/** The number in front of `what` in the last output, -1 when it is not there. */
long numberBefore(const std::string& what) {
    const size_t at = g_log.find(what);
    if (at == std::string::npos) return -1;
    size_t from = at;
    while (from > 0 && g_log[from - 1] >= '0' && g_log[from - 1] <= '9') --from;
    return from == at ? -1 : std::atol(g_log.substr(from, at - from).c_str());
}

struct Wav {
    std::vector<float> pcm;
    unsigned channels = 0;
    size_t frames() const { return channels ? pcm.size() / channels : 0; }
};

Wav readWav(const std::string& path) {
    Wav w;
    wav::WavInfo info{};
    std::string err;
    if (wav::readFloat(path, w.pcm, info, &err)) w.channels = info.channels;
    return w;
}

void writeWav(const std::string& path, const std::vector<float>& pcm, uint16_t channels) {
    std::string err;
    if (!wav::writeFloat16(path, pcm.data(), pcm.size(), 48000, channels, &err))
        std::printf("  cannot write %s: %s\n", path.c_str(), err.c_str());
}

std::vector<float> readFloats(const std::string& path) {
    const std::string s = slurp(path);
    std::vector<float> v(s.size() / sizeof(float));
    std::copy(s.data(), s.data() + v.size() * sizeof(float), reinterpret_cast<char*>(v.data()));
    return v;
}

/** Energy of L - R (`sign` -1) or of L + R (+1) over the file. */
double energy(const Wav& w, float sign) {
    double e = 0.0;
    for (size_t i = 0; i < w.frames(); ++i) {
        const double v = w.pcm[2 * i] + sign * w.pcm[2 * i + 1];
        e += v * v;
    }
    return e;
}

constexpr double kSeconds = 8.0;
constexpr long kOpusFrames = 400;   // of kSeconds at 20 ms

std::string g_enc, g_dec, g_modem;
std::vector<float> g_source;   // two talkers by turns

/** Left and right of `out` are where the source has them. */
void inPlace(const Wav& out, const std::string& name, double need_db) {
    check(out.channels == 2 && out.frames() >= g_source.size() / 2,
          name + ": two channels of the program's length");
    if (out.channels != 2 || out.frames() < g_source.size() / 2) return;
    const size_t to = g_source.size() / 2;
    const gw_test::Separation in = gw_test::separation(g_source, 48000, to);
    const gw_test::Separation got = gw_test::separation(out.pcm, 48000, to);
    std::printf("  %-28s separation L %.1f R %.1f dB, level L %+.2f R %+.2f dB\n", name.c_str(),
                got.left_db, got.right_db, got.left_level_db - in.left_level_db,
                got.right_level_db - in.right_level_db);
    check(got.left_blocks > 5 && got.right_blocks > 5 && got.left_db >= need_db &&
              got.right_db >= need_db, name + ": left and right in place");
    check(std::fabs(got.left_level_db - in.left_level_db) <= 1.0 &&
              std::fabs(got.right_level_db - in.right_level_db) <= 1.0,
          name + ": levels within 1 dB of the source");
}

void twoChannelPrograms() {
    struct Case { const char* name; const char* tx; const char* rx; const char* form; bool pairs; };
    const Case cases[] = {
        {"music_64qam", "-m qam64 -f 2/3", "-m qam64 -f 2/3", "Opus stereo", false},
        {"voice_64qam", "-m qam64 -f 2/3 --content voice", "-m qam64 -f 2/3", "Mid and Side", true},
        {"layers_60", "--layers 2/3+2/3", "", "Mid and Side", true},
        {"layers_56", "--layers 1/2+1/3", "", "Mid and Side", true},
        // Voice needs the whole weak layer for the Side to keep 20 dB here.
        {"layers_56_voice", "--layers 1/2+1/3 --content voice --side-bps 6800", "",
         "Mid and Side", true},
    };
    check(linkModeForLayers(FECRate::Rate_2_3, FECRate::Rate_2_3, 2) == 60 &&
              linkModeForLayers(FECRate::Rate_1_2, FECRate::Rate_1_3, 2) == 56,
          "the layered modes of this test are 60 and 56");
    for (const Case& c : cases) {
        const std::string raw = std::string(c.name) + ".raw", wav = std::string(c.name) + ".wav";
        check(run(g_enc, "-i stereo.wav -o " + raw + " " + c.tx) == 0 && said(c.form),
              std::string(c.name) + ": encoded as " + c.form);
        check(run(g_dec, "-i " + raw + " -o " + wav + " " + c.rx) == 0,
              std::string(c.name) + ": decoded");
        if (c.pairs)
            check(numberBefore(" pairs") == kOpusFrames && numberBefore(" Sides lost") == 0 &&
                      numberBefore(" Sides late") == 0,
                  std::string(c.name) + ": every pair with its Side, the first frame's too");
        inPlace(readWav(wav), c.name, 20.0);
    }
    // The received Side alone, on a clean signal, is the whole stereo image.
    check(run(g_dec, "-i layers_60.raw -o received.wav --side received") == 0,
          "--side received decodes");
    inPlace(readWav("received.wav"), "layers_60 received Side", 20.0);
}

/** A one-channel program: the file is what an Opus encoder and decoder of the
 *  tools' settings give, byte for byte. */
void monoProgram() {
    std::vector<float> mono(g_source.size() / 2);
    for (size_t i = 0; i < mono.size(); ++i) mono[i] = g_source[2 * i] + g_source[2 * i + 1];
    writeWav("mono.wav", mono, 1);
    const Wav src = readWav("mono.wav");

    OpusConfig oc;
    oc.sample_rate = 48000;
    oc.channels    = 1;
    oc.bitrate     = 24000;
    oc.frame_ms    = 20.f;
    oc.vbr         = false;
    oc.content     = OpusContentType::Music;
    oc.inband_fec  = false;
    OpusAudioEncoder enc(oc);
    OpusConfig dc;
    dc.sample_rate = 48000;
    dc.channels    = 1;
    dc.bitrate     = 32000;
    dc.frame_ms    = 20.f;
    OpusAudioDecoder dec(dc);
    std::vector<float> want, pcm;
    std::vector<uint8_t> packet;
    for (size_t at = 0; at + 960 <= src.pcm.size(); at += 960) {
        if (!enc.encode(src.pcm.data() + at, packet)) break;
        if (dec.decode(packet.data(), packet.size(), pcm) > 0)
            want.insert(want.end(), pcm.begin(), pcm.end());
    }
    writeWav("mono_want.wav", want, 1);

    check(run(g_enc, "-i mono.wav -o mono.raw -m qam64 -f 2/3") == 0 && said("mono"),
          "a mono WAV is sent as mono");
    check(run(g_dec, "-i mono.raw -o mono_out.wav -m qam64 -f 2/3") == 0 &&
              said("1 channel, mono"), "a mono stream decodes to one channel");
    check(!slurp("mono_want.wav").empty() && slurp("mono_out.wav") == slurp("mono_want.wav"),
          "the one-channel file is the codec's output, byte for byte");
    check(run(g_enc, "-i mono.wav -o mono_l.raw --layers 2/3+2/3") == 0 &&
              run(g_dec, "-i mono_l.raw -o mono_l.wav") == 0 && said("1 channel, mono"),
          "a mono program in a layered mode stays one channel");
}

/** Noise between the loss points of the two layers: the Mid comes through
 *  whole, the Sides do not. */
void betweenTheLayers(const std::string& name, uint8_t mode) {
    std::vector<float> x = readFloats(name + ".raw");
    const Wav clean = readWav(name + ".wav");
    OFDMParams ofdm;
    ofdm.fft_size = 256;
    ofdm.sample_rate = 48000;
    ofdm.target_bw_hz = autoSignalBandwidthHz(48000, 12000.f);
    const BandEdges band = occupiedBandEdgesHz(ofdm);
    double power = 0.0;
    for (const float v : x) power += static_cast<double>(v) * v;
    power /= static_cast<double>(std::max<size_t>(1, x.size()));
    const double esn0 = 0.5 * (linkModeLossPointDb(mode) + linkModeLpLossPointDb(mode));
    // Es/N0 is the signal over the noise inside the occupied band.
    const double variance = power * std::pow(10.0, -esn0 / 10.0) * 24000.0 /
                            (band.high_hz - band.low_hz);
    std::mt19937_64 rng(20 + mode);
    std::normal_distribution<float> noise(0.f, static_cast<float>(std::sqrt(variance)));
    for (float& v : x) v += noise(rng);
    std::ofstream("noisy.raw", std::ios::binary)
        .write(reinterpret_cast<const char*>(x.data()),
               static_cast<std::streamsize>(x.size() * sizeof(float)));

    const std::string what = name + " at " + std::to_string(esn0) + " dB Es/N0: ";
    check(run(g_dec, "-i noisy.raw -o noisy.wav") == 5 && said("lock losses 0") && said("of Side's layer failed"),
          what + "decoded, the strong layer whole, and the weak one's losses are told");
    const long pairs = numberBefore(" pairs"), lost = numberBefore(" Sides lost");
    std::printf("  %-28s %ld pairs, %ld Sides lost\n", (name + " in noise").c_str(), pairs, lost);
    check(pairs == kOpusFrames, what + "no Mid lost");
    check(lost > kOpusFrames / 2, what + "the noise takes the weak layer");
    const Wav out = readWav("noisy.wav");
    check(out.channels == 2 && out.frames() == clean.frames() && clean.frames() > 0,
          what + "as long as the clean decode");
    if (out.channels == 2 && out.frames() == clean.frames()) {
        // The Mid, (L + R) / 2, is the clean one.
        const double db = 10.0 * std::log10(energy(out, 1.f) / energy(clean, 1.f));
        check(std::fabs(db) <= 1.0, what + "the whole program is audible");
    }
    check(run(g_dec, "-i noisy.raw -o alone.wav --side received") == 5,
          what + "--side received decodes");
    const Wav alone = readWav("alone.wav");
    if (alone.channels == 2 && out.channels == 2)
        check(energy(alone, -1.f) < energy(out, -1.f),
              what + "the received Side alone has less width than the blend");
}

void refusals() {
    const auto refused = [](const std::string& tool, const std::string& args,
                            const std::string& sentence) {
        const int rc = run(tool, args);
        check(rc != 0 && said(sentence), "refused with \"" + sentence + "\": " + args);
    };
    const std::string in = "-i stereo.wav -o no.raw ";
    refused(g_enc, in + "--stereo wide", "is not a valid value for --stereo");
    refused(g_enc, in + "--content noise", "is not a valid value for --content");
    refused(g_enc, in + "--layers 2/3", "is not a valid value for --layers");
    refused(g_enc, in + "--layers 2/3+9/10", "has no layered mode 2/3+9/10 with ratio 2");
    refused(g_enc, in + "--layers 2/3+2/3 --alpha 4", "is not a valid value for --alpha");
    refused(g_enc, in + "--alpha 2", "--alpha goes with --layers");
    refused(g_enc, in + "--layers 2/3+2/3 -m qpsk", "--layers takes the place of -m and -f");
    refused(g_enc, in + "--layers 2/3+2/3 -b 24000", "-b does not go with --layers");
    refused(g_enc, in + "--mid-bps 12000", "--mid-bps and --side-bps go with --layers");
    refused(g_enc, in + "--layers 2/3+2/3 --mid-bps 200000", "lower --mid-bps");
    refused(g_enc, in + "--layers 2/3+2/3 --side-bps 200000", "lower --side-bps");
    refused(g_enc, in + "--layers 2/3+2/3 --stereo opus --side-bps 8000", "--side-bps goes with Mid and Side");
    refused(g_enc, "-i mono.wav -o no.raw --stereo ms", "need a two-channel input");
    refused(g_enc, in + "--stereo ms -b 8000", "--stereo ms needs at least");
    refused(g_enc, in + "--layers 1/2+1/3 -c 1500 -F 1024", "too narrow for stereo");
    refused(g_dec, "-i layers_60.raw -o no.wav --side both", "is not a valid value for --side");
    refused(g_modem, "-d 1 --layers 2/3+9/10", "has no layered mode");
    refused(g_modem, "-d 1 --layers 1/2+1/3 -c 1500 -F 1024", "too narrow for stereo");
    check(!fs::exists("no.raw") && !fs::exists("no.wav"), "a refusal leaves no file");

    check(run(g_enc, "-i stereo.wav -o low.raw -b 9000") == 0 &&
              said("is sent as mono; stereo needs 24000 bps"),
          "a rate too low for stereo says what would be enough");

    for (const std::string& tool : {g_enc, g_modem}) {
        check(run(tool, "-h") == 0 && said("--stereo") && said("--layers") && said("--alpha") &&
                  said("--content") && said("--mid-bps") && said("--side-bps"),
              "the help of a sending tool lists the stereo options");
    }
    check(run(g_dec, "-h") == 0 && said("--side") && said("--layers"),
          "the help of gw_decode lists --side and --layers");
}

void modem() {
    check(run(g_modem, "-d 3") == 0 && said("Hz mono,") && said("Audio heard  : Mono"),
          "gw_modem sends and hears mono by default");
    check(run(g_modem, "-d 3 --stereo auto -m qam64 -f 2/3") == 0 && said("Hz stereo,") &&
              said("Audio heard  : Stereo"), "gw_modem: Opus stereo");
    check(run(g_modem, "-d 4 --layers 2/3+2/3") == 0 && said("Hz Mid and Side,") &&
              said("Audio heard  : Stereo") && said("Payload match") && said("(100.0%)") &&
              numberBefore(" pairs") > 0 && numberBefore(" Sides lost") == 0,
          "gw_modem: Mid and Side on their layers");
    // Mid arrives whole and no Side does: the run says so, and does not pass.
    const std::string weak = "-d 4 --layers 2/3+2/3 --snr 8";
    check(run(g_modem, weak) == 5 && said("RX OK (CRC)") && said("(100.0%)") && said("of Side's layer failed"),
          "gw_modem: a layer that fails fails the run");
    check(run(g_modem, weak + " --min-accepted 0") == 0 && said("Side's layer"),
          "gw_modem: unless the limit allows it");
    // What the loader has to say about a plan file reaches the user.
    std::ofstream("typo.json") << R"({"version": 5, "carriers": [{"layer": {"mid_rate": "2/3", "side_rate": "2/3", "ratio": 2}}]})";
    check(run(g_enc, "-i stereo.wav -o typo.raw --plan typo.json") == 0 && said("Note: typo.json: ") && said("layer"),
          "gw_encode prints the notes on a plan file");
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 5) {
        std::printf("usage: cli_stereo_test <gw_encode> <gw_decode> <gw_modem> <work dir>\n");
        return 2;
    }
    g_enc = fs::absolute(argv[1]).string();
    g_dec = fs::absolute(argv[2]).string();
    g_modem = fs::absolute(argv[3]).string();
    const fs::path dir = fs::path(argv[4]) / "cli_stereo";
    fs::remove_all(dir);
    fs::create_directories(dir);
    fs::current_path(dir);

    writeWav("stereo.wav", gw_test::talkersByTurns(kSeconds, 1.0), 2);
    g_source = readWav("stereo.wav").pcm;

    twoChannelPrograms();
    monoProgram();
    betweenTheLayers("layers_60", 60);
    betweenTheLayers("layers_56", 56);
    refusals();
    modem();

    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
