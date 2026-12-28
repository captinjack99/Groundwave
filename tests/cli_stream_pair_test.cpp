/**
 * @file cli_stream_pair_test.cpp
 * @brief gw_decode on a stereo stream (Mid and Side) that is stream 0, and on the same
 *        program as stream 2: both have to come out alike.
 *
 * Usage (from ctest): cli_stream_pair_test <gw_decode> <work dir>
 */
#include "../cli/cli_link.hpp"
#include "../cli/cli_stereo.hpp"
#include "../cli/wav_io.hpp"
#include "carrier_link.hpp"
#include "iq_converter.hpp"
#include "speech_like.hpp"
#include "stereo_encoder.hpp"

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace gw;
namespace fs = std::filesystem;

namespace {

int g_failed = 0;

void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failed; std::printf("  FAIL: %s\n", what.c_str()); }
}

/** A station that sends `lr` as Mid and Side on stream `id`. */
void station(const std::string& path, int mode, uint8_t id, bool layered, const std::vector<float>& lr) {
    OFDMParams ofdm;
    ofdm.fft_size = 256;
    ofdm.modulation = layered ? Modulation::QPSK : Modulation::QAM16;
    ofdm.sample_rate = 48000;
    ofdm.target_bw_hz = autoSignalBandwidthHz(48000, 12000.f);
    const CarrierLinkConfig cfg = cli::makeCliStreamConfig(ofdm, mode, true);
    CarrierTx tx(cfg);
    ServiceDescriptor d;
    d.station = "Pair";
    ServiceStream s;
    s.id = id;
    s.form = ServiceForm::MidSide;
    s.voice = true;
    d.streams.push_back(s);
    check(tx.setDescriptor(d), "the descriptor is taken");

    OpusConfig oc;
    oc.sample_rate = 48000;
    oc.channels = 1;
    oc.frame_ms = 20.f;
    oc.content = OpusContentType::Voice;
    oc.application = OpusApplication::VoIP;
    oc.inband_fec = true;
    StereoEncoder enc(oc, 12000, 12000);
    IQUpconverter up(48000, 12000.f);
    std::ofstream out(path, std::ios::binary);
    uint64_t air = 0;
    const auto frame = [&]() {
        ComplexBuf bb;
        tx.emitFrame(bb);
        std::vector<float> pb;
        up.upconvert(bb, pb);
        air += pb.size();
        out.write(reinterpret_cast<const char*>(pb.data()), static_cast<std::streamsize>(pb.size() * sizeof(float)));
    };
    const size_t n = enc.frameSamples();
    double sent_s = 0.0;
    for (size_t at = 0; at + n <= lr.size() / 2; at += n) {
        StereoFrame f;
        check(enc.encode(lr.data() + 2 * at, f), "Opus encodes");
        check(tx.pushPair(id, f.mid.data(), f.mid.size(), f.side.data(), f.side.size(), f.pair, 0.020) ==
                  CarrierPairPush::Both, "both packets are taken");
        sent_s += 0.020;
        while (sent_s * 48000.0 >= static_cast<double>(air + tx.nextFrameSamples())) frame();
    }
    while (tx.queuedBytes() > 0 || tx.framesUntilSent() > 0 ||
           (layered && (tx.queuedBytes(1) > 0 || tx.framesUntilSent(1) > 0)))
        frame();
    const std::vector<float> quiet(cli::cliTailSamples(cfg), 0.f);
    out.write(reinterpret_cast<const char*>(quiet.data()), static_cast<std::streamsize>(quiet.size() * sizeof(float)));
}

struct Heard { int rc = -1; long pairs = -1, lost = -1, share = -1; unsigned channels = 0; double left_db = 0, right_db = 0; };

Heard decode(const std::string& dec, const std::string& raw, const std::string& args) {
    std::remove("out.wav");
    std::string line = "\"" + dec + "\" -i " + raw + " -o out.wav " + args + " > run.log 2>&1";
#ifdef _WIN32
    line = "\"" + line + "\"";
#endif
    Heard h;
    h.rc = std::system(line.c_str());
    std::ifstream f("run.log");
    std::ostringstream t;
    t << f.rdbuf();
    const std::string log = t.str();
    const size_t at = log.find("Mid and Side: ");
    if (at != std::string::npos)
        std::sscanf(log.c_str() + at, "Mid and Side: %ld pairs, %ld Sides lost, %*d Sides late, true Side %ld",
                    &h.pairs, &h.lost, &h.share);
    std::vector<float> pcm;
    wav::WavInfo info{};
    std::string err;
    if (wav::readFloat("out.wav", pcm, info, &err)) h.channels = info.channels;
    if (h.channels == 2) {
        const gw_test::Separation s = gw_test::separation(pcm, 0, pcm.size() / 2);
        h.left_db = s.left_db;
        h.right_db = s.right_db;
    }
    return h;
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    const std::string dec = fs::absolute(argv[1]).string();
    const fs::path dir = fs::path(argv[2]) / "cli_stream_pair";
    fs::remove_all(dir);
    fs::create_directories(dir);
    fs::current_path(dir);
    const std::vector<float> lr = gw_test::talkersByTurns(12.0, 1.0);
    struct Case { const char* name; int mode; bool layered; const char* args; };
    const int uniform = linkModeIndex(Modulation::QAM16, FECRate::Rate_3_4);
    const Case cases[] = {{"one layer, 16-QAM 3/4", uniform, false, "-m qam16 -f 3/4"},
                          {"two layers, mode 60", 60, true, "--layers 2/3+2/3"}};
    for (const Case& c : cases) {
        Heard h[2];
        for (int k = 0; k < 2; ++k) {
            const std::string raw = "s" + std::to_string(k) + ".raw";
            station(raw, c.mode, k ? 2 : 0, c.layered, lr);
            h[k] = decode(dec, raw, c.args);
            std::printf("  %-22s stream %d: exit %d, %u channels, %ld pairs, %ld Sides lost, true Side %ld %%, "
                        "separation %.1f and %.1f dB\n", c.name, k ? 2 : 0, h[k].rc, h[k].channels, h[k].pairs,
                        h[k].lost, h[k].share, h[k].left_db, h[k].right_db);
        }
        check(h[1].channels == 2 && h[1].pairs == h[0].pairs && h[1].lost <= h[0].lost + 1,
              std::string(c.name) + ": stream 2 comes out as stream 0 does");
    }
    std::printf("%d failed\n", g_failed);
    return g_failed ? 1 : 0;
}
