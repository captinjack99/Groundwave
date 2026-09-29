/**
 * @file cli_roundtrip_test.cpp
 * @brief gw_encode -> gw_decode round trip at every FEC rate.
 *
 * The command-line tools are the only complete transmit and receive programs
 * that run without a soundcard, and the only ones a user can script. They
 * have carried their own copies of the frame-capacity, rate-table and
 * CRC-offset arithmetic, and each copy has been wrong at some point: a
 * decoder rate table listing 5 of the 11 rates (silent fallback to 1/2), a
 * frame capacity taken from infoBytes() instead of payloadBytes() (the CRC
 * lands one byte late at every rate whose k is not a multiple of 8), a
 * decoder that demodulated one symbol per codeword and never decoded
 * anything. This test runs the real executables.
 *
 * For each of the 11 LDPC rates it writes a 16-bit mono 48 kHz WAV (a 1 kHz
 * tone, 20 Opus frames long), runs
 *
 *     gw_encode -i tone.wav -o tone.raw -f <rate> -b <bps> --headless
 *     gw_decode -i tone.raw -o out.wav  -f <rate>
 *
 * (QPSK, FFT 256, 48 kHz, 12 kHz centre: the tools' defaults) and requires
 * both to exit 0 and the decoder's own report, "Frames: N ok, M failed CRC",
 * to show every encoded frame passing CRC and none failing. The Opus bitrate
 * is chosen per rate so one CBR packet fits the frame payload
 * payloadBytes() - FRAME_OVERHEAD, the same capacity the encoder enforces.
 *
 * Usage (from ctest): cli_roundtrip_test <gw_encode> <gw_decode> <work dir>
 * Exits non-zero if any assertion fails.
 */

#include "types.hpp"
#include "frame.hpp"
#include "ldpc.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#ifndef _WIN32
#include <sys/wait.h>
#endif

using namespace gw;

namespace {

int g_passed = 0;
int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) { ++g_passed; std::printf("  [PASS] %s\n", msg); }            \
        else      { ++g_failed; std::printf("  [FAIL] %s\n", msg); }            \
    } while (0)

constexpr uint32_t kRate        = 48000;
constexpr size_t   kFrameSamps  = 960;   // 20 ms at 48 kHz
constexpr size_t   kFrames      = 20;

bool writeToneWav(const std::string& path) {
    const size_t n = kFrameSamps * kFrames;
    std::vector<uint8_t> v;
    auto put16 = [&](uint16_t x) { v.push_back(uint8_t(x)); v.push_back(uint8_t(x >> 8)); };
    auto put32 = [&](uint32_t x) { for (int i = 0; i < 4; ++i) v.push_back(uint8_t(x >> (8 * i))); };
    v.insert(v.end(), {'R', 'I', 'F', 'F'});
    put32(static_cast<uint32_t>(36 + 2 * n));
    v.insert(v.end(), {'W', 'A', 'V', 'E', 'f', 'm', 't', ' '});
    put32(16); put16(1); put16(1); put32(kRate); put32(kRate * 2); put16(2); put16(16);
    v.insert(v.end(), {'d', 'a', 't', 'a'});
    put32(static_cast<uint32_t>(2 * n));
    for (size_t i = 0; i < n; ++i) {
        const double s = 0.5 * std::sin(2.0 * M_PI * 1000.0 *
                                        static_cast<double>(i) / kRate);
        put16(static_cast<uint16_t>(static_cast<int16_t>(std::lround(s * 32767.0))));
    }
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const size_t w = std::fwrite(v.data(), 1, v.size(), f);
    return std::fclose(f) == 0 && w == v.size();
}

std::string quote(const std::string& s) { return "\"" + s + "\""; }

// Run a command line; returns the program's exit status.
int run(const std::string& cmd) {
#ifdef _WIN32
    // cmd.exe strips the first and last quote of a line that starts with
    // one, so wrap the whole command once more.
    const std::string line = "\"" + cmd + "\"";
    return std::system(line.c_str());
#else
    const int rc = std::system(cmd.c_str());
    if (rc == -1) return -1;
    return WIFEXITED(rc) ? WEXITSTATUS(rc) : -1;
#endif
}

std::string slurp(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: cli_roundtrip_test <gw_encode> <gw_decode> <work dir>\n");
        return 2;
    }
    const std::string enc = argv[1], dec = argv[2], dir = argv[3];
    std::printf("=== gw_encode -> gw_decode round trip, every FEC rate ===\n");

    const std::string wav = dir + "/cli_rt_tone.wav";
    const std::string raw = dir + "/cli_rt_tone.raw";
    const std::string out = dir + "/cli_rt_out.wav";
    const std::string elog = dir + "/cli_rt_enc.log";
    const std::string dlog = dir + "/cli_rt_dec.log";
    CHECK(writeToneWav(wav), "wrote a 20-frame 16-bit mono 48 kHz tone WAV");

    struct R { FECRate r; const char* arg; };
    const R rates[] = {
        { FECRate::Rate_1_4, "1/4" }, { FECRate::Rate_1_3, "1/3" },
        { FECRate::Rate_2_5, "2/5" }, { FECRate::Rate_1_2, "1/2" },
        { FECRate::Rate_3_5, "3/5" }, { FECRate::Rate_2_3, "2/3" },
        { FECRate::Rate_3_4, "3/4" }, { FECRate::Rate_4_5, "4/5" },
        { FECRate::Rate_5_6, "5/6" }, { FECRate::Rate_8_9, "8/9" },
        { FECRate::Rate_9_10, "9/10" },
    };

    for (const auto& rt : rates) {
        LDPCEncoder probe(rt.r, LDPCBlockSize::Short);
        const size_t cap = probe.payloadBytes() - constants::FRAME_OVERHEAD;
        // One CBR packet (bps x 20 ms / 8 bytes) plus its 3-byte header must
        // fit with a byte to spare; round down to a whole kbps, cap at the
        // tools' 32 kbps default.
        long bps = static_cast<long>((cap - PACKET_HEADER_BYTES - 1) * 8 * 50);
        bps = std::min<long>(32000, (bps / 1000) * 1000);

        std::remove(raw.c_str());
        std::remove(out.c_str());
        const int rc_e = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(raw) +
                             " -f " + rt.arg + " -b " + std::to_string(bps) +
                             " --headless 2> " + quote(elog));
        const int rc_d = (rc_e == 0)
            ? run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) +
                  " -f " + rt.arg + " 2> " + quote(dlog))
            : -1;

        size_t ok = 0, bad = 0;
        bool parsed = false;
        if (rc_d >= 0) {
            const std::string log = slurp(dlog);
            const size_t at = log.find("Frames: ");
            if (at != std::string::npos) {
                unsigned long a = 0, b = 0;
                parsed = std::sscanf(log.c_str() + at, "Frames: %lu ok, %lu failed",
                                     &a, &b) == 2;
                ok = a; bad = b;
            }
        }
        if (rc_e != 0) std::printf("    encoder said: %s", slurp(elog).c_str());
        if (rc_d != 0 && rc_d != -1) std::printf("    decoder said: %s", slurp(dlog).c_str());

        char msg[220];
        std::snprintf(msg, sizeof(msg),
                      "rate %-4s (payload %zu B, Opus %ld bps): encode exit %d, "
                      "decode exit %d, %zu frames pass CRC, %zu fail (expect %zu/0)",
                      rt.arg, probe.payloadBytes(), bps, rc_e, rc_d, ok, bad, kFrames);
        CHECK(rc_e == 0 && rc_d == 0 && parsed && ok == kFrames && bad == 0, msg);
    }

    std::remove(wav.c_str());
    std::remove(raw.c_str());
    std::remove(out.c_str());
    std::remove(elog.c_str());
    std::remove(dlog.c_str());
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
