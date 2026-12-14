/**
 * @file cli_roundtrip_test.cpp
 * @brief gw_encode -> gw_decode at every mode the tools accept, the failure
 *        exits, and the proof that the tools add nothing to the format.
 *
 * gw_encode, gw_decode and gw_modem all send and receive through
 * gw::CarrierTx / gw::CarrierRx. This test runs the real executables:
 *
 *  1. Round trip. For every -m/-f pair in the link mode table that the tools
 *     accept, a 20-frame 16-bit mono 48 kHz tone WAV goes through
 *
 *         gw_encode -i tone.wav -o tone.raw -m <mod> -f <rate> --headless
 *         gw_decode -i tone.raw -o out.wav  -m <mod> -f <rate>
 *
 *     (FFT 256, 48 kHz, 12 kHz center: the tools' defaults). Both must exit 0
 *     and the audio must come back with the expected length (20 Opus frames,
 *     19200 samples). A mode whose net rate is below what Opus needs at its
 *     6000 bps minimum is refused by gw_encode instead (exit 1, nothing
 *     written); the test computes which modes those are from
 *     carrierNetBitrate, independently of the tool.
 *  2. Failures. A pair that is not in the table is refused with the list; an
 *     Opus bitrate the mode cannot carry is refused; a file cut off inside the
 *     preamble, a file of noise, and a file in the layout of the earlier
 *     encoder (one preamble, then one codeword per frame) make gw_decode exit
 *     nonzero with a line that says why; a file cut off inside a later frame
 *     still decodes what is there, with a warning.
 *  3. Interop (CLI-02). Complex baseband that CarrierTx made in this process
 *     is up-converted into a file and decoded by gw_decode, and the audio
 *     equals what the same packets decode to here; a file gw_encode wrote is
 *     decoded by CarrierRx in this process and the packets equal the ones
 *     the same Opus encoder makes here. Neither tool contributes anything to
 *     the format beyond reading and writing the file.
 *
 * Usage (from ctest): cli_roundtrip_test <gw_encode> <gw_decode> <work dir>
 * Exits non-zero if any assertion fails.
 */

#include "types.hpp"
#include "ofdm.hpp"
#include "ldpc.hpp"
#include "link_frame.hpp"
#include "carrier_link.hpp"
#include "opus_codec.hpp"
#include "iq_converter.hpp"
#include "../cli/cli_link.hpp"
#include "../cli/wav_io.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <random>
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
constexpr float    kCenter      = 12000.f;
constexpr size_t   kFrameSamps  = 960;   // 20 ms at 48 kHz
constexpr size_t   kFrames      = 20;

bool writeToneWav(const std::string& path, size_t opus_frames) {
    const size_t n = kFrameSamps * opus_frames;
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

bool fileExists(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    return static_cast<bool>(in);
}

bool contains(const std::string& hay, const char* needle) {
    return hay.find(needle) != std::string::npos;
}

bool writeFloats(const std::string& path, const float* v, size_t n) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const size_t w = std::fwrite(v, sizeof(float), n, f);
    return std::fclose(f) == 0 && w == n;
}

std::vector<float> readFloats(const std::string& path) {
    const std::string b = slurp(path);
    std::vector<float> v(b.size() / sizeof(float));
    if (!v.empty()) std::memcpy(v.data(), b.data(), v.size() * sizeof(float));
    return v;
}

// The carrier the tools build for these arguments (cli_link.hpp is what they
// call; the numbers it is given here are the tools' defaults).
CarrierLinkConfig toolConfig(int mode, uint32_t fft = 256, uint32_t sr = kRate,
                             float center = kCenter) {
    OFDMParams ofdm;
    ofdm.fft_size     = static_cast<uint16_t>(fft);
    ofdm.modulation   = Modulation::QPSK;
    ofdm.sample_rate  = sr;
    const float nyq   = static_cast<float>(sr) / 2.f;
    ofdm.target_bw_hz = 2.f * 0.8f * std::min(center, nyq - center);
    return cli::makeCliLinkConfig(ofdm, mode, true);
}

// Complex baseband -> the real passband the tools write.
std::vector<float> upconvert(const ComplexBuf& bb, uint32_t sr = kRate,
                             float center = kCenter) {
    IQUpconverter up(sr, center);
    std::vector<float> pb;
    up.upconvert(bb, pb);
    return pb;
}

// A tone as float PCM, `frames` Opus frames long.
std::vector<float> tonePcm(size_t frames) {
    std::vector<float> pcm(kFrameSamps * frames);
    for (size_t i = 0; i < pcm.size(); ++i)
        pcm[i] = 0.5f * static_cast<float>(
            std::sin(2.0 * M_PI * 1000.0 * static_cast<double>(i) / kRate));
    return pcm;
}

OpusConfig toolOpus(uint32_t bps) {
    OpusConfig oc;
    oc.sample_rate = kRate;
    oc.channels    = 1;
    oc.bitrate     = bps;
    oc.frame_ms    = 20.f;
    oc.vbr         = false;
    oc.content     = OpusContentType::Music;
    oc.inband_fec  = false;
    return oc;
}

constexpr int kQpskHalf = 8;   // QPSK 1/2 in the mode table

} // namespace

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: cli_roundtrip_test <gw_encode> <gw_decode> <work dir>\n");
        return 2;
    }
    const std::string enc = argv[1], dec = argv[2], dir = argv[3];

    const std::string wav  = dir + "/cli_rt_tone.wav";
    const std::string raw  = dir + "/cli_rt_tone.raw";
    const std::string out  = dir + "/cli_rt_out.wav";
    const std::string elog = dir + "/cli_rt_enc.log";
    const std::string dlog = dir + "/cli_rt_dec.log";
    CHECK(linkMode(kQpskHalf) && linkMode(kQpskHalf)->mod == Modulation::QPSK &&
          linkMode(kQpskHalf)->rate == FECRate::Rate_1_2,
          "mode 8 is QPSK 1/2 (the tests below lean on it)");
    CHECK(writeToneWav(wav, kFrames), "wrote a 20-frame 16-bit mono 48 kHz tone WAV");

    // ---------------------------------------------------------------- 1
    std::printf("\n=== 1. gw_encode -> gw_decode at every mode the tools accept ===\n");
    int tried = 0, round_tripped = 0, refused_weak = 0;
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const LinkMode* m = linkMode(static_cast<uint8_t>(i));
        if (!m || m->repeat != 1) continue;
        if (cli::cliLinkMode(m->mod, m->rate) != static_cast<int>(i)) continue;
        ++tried;
        const std::string mt = cli::modToken(m->mod), ft = cli::fecToken(m->rate);

        const CarrierLinkConfig cfg = toolConfig(static_cast<int>(i));
        const double net = carrierNetBitrate(cfg, static_cast<uint8_t>(i));
        const bool opus_fits = net > 0.0 && cli::fitOpusBps(net) >= 6000;

        std::remove(raw.c_str());
        std::remove(out.c_str());
        const int rc_e = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(raw) +
                             " -m " + mt + " -f " + ft + " --headless 2> " + quote(elog));
        char msg[260];
        if (!opus_fits) {
            ++refused_weak;
            std::snprintf(msg, sizeof(msg),
                "mode %u %s %s (net %.0f bit/s, too little for Opus): gw_encode "
                "refuses (exit %d) and writes nothing", i, mt.c_str(), ft.c_str(),
                net, rc_e);
            CHECK(rc_e == 1 && !fileExists(raw) && contains(slurp(elog), "6000"), msg);
            continue;
        }
        const int rc_d = (rc_e == 0)
            ? run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) +
                  " -m " + mt + " -f " + ft + " 2> " + quote(dlog))
            : -1;
        if (rc_e != 0) std::printf("    encoder said: %s", slurp(elog).c_str());
        if (rc_d > 0)  std::printf("    decoder said: %s", slurp(dlog).c_str());

        std::vector<float> pcm;
        wav::WavInfo info{};
        std::string err;
        const bool read_ok = rc_d == 0 && wav::readFloat(out, pcm, info, &err);
        std::snprintf(msg, sizeof(msg),
            "mode %2u %-7s %-4s (net %6.0f bit/s): encode exit %d, decode exit %d, "
            "%zu audio samples (expect %zu)", i, mt.c_str(), ft.c_str(), net, rc_e,
            rc_d, read_ok ? pcm.size() : size_t(0), kFrames * kFrameSamps);
        const bool good = rc_e == 0 && rc_d == 0 && read_ok &&
                          pcm.size() == kFrames * kFrameSamps && info.channels == 1 &&
                          info.sample_rate == kRate;
        CHECK(good, msg);
        if (good) ++round_tripped;
    }
    {
        char msg[200];
        std::snprintf(msg, sizeof(msg),
            "%d modes tried: %d round-tripped, %d refused as too weak for Opus",
            tried, round_tripped, refused_weak);
        CHECK(tried >= 40 && round_tripped + refused_weak == tried && round_tripped >= 30, msg);
    }
    {
        // Another numerology through both tools: FFT 512, 96 kHz, center 24 kHz.
        std::remove(raw.c_str());
        std::remove(out.c_str());
        const int rc_e = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(raw) +
                             " -m qpsk -f 3/4 -F 512 -s 96000 -c 24000 --headless 2> " +
                             quote(elog));
        const int rc_d = (rc_e == 0)
            ? run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) +
                  " -m qpsk -f 3/4 -F 512 -s 96000 -c 24000 2> " + quote(dlog))
            : -1;
        std::vector<float> pcm;
        wav::WavInfo info{};
        std::string err;
        const bool ok = rc_d == 0 && wav::readFloat(out, pcm, info, &err) &&
                        pcm.size() == kFrames * kFrameSamps;
        if (!ok) std::printf("    encoder said: %s    decoder said: %s",
                             slurp(elog).c_str(), slurp(dlog).c_str());
        CHECK(ok, "QPSK 3/4 at -F 512 -s 96000 -c 24000: round trip, 19200 samples");
    }

    // ---------------------------------------------------------------- 2
    std::printf("\n=== 2. refusals and failure exits ===\n");
    {
        const int rc = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(raw) +
                           " -m qam64 -f 1/4 --headless 2> " + quote(elog));
        const std::string log = slurp(elog);
        CHECK(rc != 0 && contains(log, "not in the link mode table") &&
              contains(log, "qpsk 1/2") && contains(log, "bpsk 1/4"),
              "gw_encode refuses 64-QAM 1/4 (not in the table) and lists what is");
        const int rc2 = run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) +
                            " -m qam4096 -f 1/2 2> " + quote(dlog));
        CHECK(rc2 != 0 && contains(slurp(dlog), "not in the link mode table"),
              "gw_decode refuses 4096-QAM 1/2 the same way");
    }
    {
        // BPSK 1/2: whatever it carries, 24 kbps Opus does not fit.
        std::remove(raw.c_str());
        const int rc = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(raw) +
                           " -m bpsk -f 1/2 -b 24000 --headless 2> " + quote(elog));
        CHECK(rc != 0 && !fileExists(raw) && contains(slurp(elog), "bit/s"),
              "gw_encode refuses an Opus bitrate the mode cannot carry, and writes nothing");
    }

    // A good QPSK 1/2 file, long enough to hold several frames.
    const std::string wav2 = dir + "/cli_rt_tone2.wav";
    const std::string good = dir + "/cli_rt_good.raw";
    const size_t opus_frames2 = 100;   // 2 s
    CHECK(writeToneWav(wav2, opus_frames2), "wrote a 100-frame tone WAV");
    const int rc_g = run(quote(enc) + " -i " + quote(wav2) + " -o " + quote(good) +
                         " -m qpsk -f 1/2 --headless 2> " + quote(elog));
    const std::vector<float> good_pb = readFloats(good);
    const CarrierLinkConfig qcfg = toolConfig(kQpskHalf);
    const size_t P = carrierPreambleSamples(qcfg), F = carrierFrameSamples(qcfg);
    CHECK(rc_g == 0 && good_pb.size() > P + 6 * F,
          "gw_encode wrote a QPSK 1/2 file of more than six frames");
    {
        // The layout: whole frames and the preambles the carrier places.
        const size_t every = qcfg.preamble_every_frames;
        bool fits = false;
        for (size_t nf = 1; nf < 10000 && !fits; ++nf) {
            const size_t np = every ? (nf + every - 1) / every : 1;
            fits = np * P + nf * F == good_pb.size();
        }
        CHECK(fits, "the file is a whole number of frames with the carrier's preambles");
    }
    {
        // Cut off inside the first frame: nothing to decode.
        const std::string cut = dir + "/cli_rt_cut.raw";
        writeFloats(cut, good_pb.data(), P + F / 2);
        std::remove(out.c_str());
        const int rc = run(quote(dec) + " -i " + quote(cut) + " -o " + quote(out) +
                           " -m qpsk -f 1/2 2> " + quote(dlog));
        const std::string log = slurp(dlog);
        CHECK(rc != 0 && !fileExists(out) &&
              (contains(log, "no preamble was acquired") || contains(log, "no frame was decoded")),
              "a file cut off in the first frame: gw_decode exits nonzero and says no preamble or no frame");
        // Cut off inside a later frame: what is there still decodes.
        writeFloats(cut, good_pb.data(), P + 3 * F + F / 2);
        std::remove(out.c_str());
        const int rc2 = run(quote(dec) + " -i " + quote(cut) + " -o " + quote(out) +
                            " -m qpsk -f 1/2 2> " + quote(dlog));
        std::vector<float> pcm;
        wav::WavInfo info{};
        std::string err;
        const bool read_ok = rc2 == 0 && wav::readFloat(out, pcm, info, &err);
        CHECK(rc2 == 0 && read_ok && !pcm.empty() && pcm.size() < opus_frames2 * kFrameSamps &&
              contains(slurp(dlog), "does not end on a frame boundary"),
              "a file cut off in a later frame: decodes the frames there, with a warning");
        std::remove(cut.c_str());
    }
    {
        // Exit status 5 (and the counts) when the WAV is written but some
        // codewords failed. Gate: the clean file exits 0 with every codeword
        // accepted; the same file with two frames drowned in noise exits 5,
        // names how many codewords failed, and still writes the WAV.
        const std::string bad = dir + "/cli_rt_damaged.raw";
        std::remove(out.c_str());
        const int rc_clean = run(quote(dec) + " -i " + quote(good) + " -o " + quote(out) +
                                 " -m qpsk -f 1/2 2> " + quote(dlog));
        const std::string clean_log = slurp(dlog);
        CHECK(rc_clean == 0 && fileExists(out) && !contains(clean_log, "incomplete decode"),
              "a clean file: gw_decode exits 0 and reports no incomplete decode");

        std::vector<float> dmg = good_pb;
        std::mt19937 rng(99);
        std::normal_distribution<float> nd(0.f, 3.0f);
        for (size_t i = P + 3 * F; i < P + 5 * F && i < dmg.size(); ++i) dmg[i] += nd(rng);
        writeFloats(bad, dmg.data(), dmg.size());
        std::remove(out.c_str());
        const int rc_bad = run(quote(dec) + " -i " + quote(bad) + " -o " + quote(out) +
                               " -m qpsk -f 1/2 2> " + quote(dlog));
        const std::string bad_log = slurp(dlog);
        std::printf("    damaged file, decoder said: %s", bad_log.c_str());
        CHECK(rc_bad == 5 && fileExists(out) && contains(bad_log, "incomplete decode") &&
              contains(bad_log, "codewords failed"),
              "two frames drowned in noise: gw_decode exits 5, prints the counts, writes the WAV");
        std::remove(bad.c_str());

        // Not-a-number samples in the file: the receiver removes them and the
        // decoder says so on standard error, with the count. The clean file
        // above said nothing of the kind.
        CHECK(!contains(clean_log, "valid number"), "a clean file: no warning about input samples");
        const std::string nanf = dir + "/cli_rt_nan.raw";
        std::vector<float> nn = good_pb;
        for (size_t i = P + 3 * F; i < P + 3 * F + 3 && i < nn.size(); ++i)
            nn[i] = std::numeric_limits<float>::quiet_NaN();
        writeFloats(nanf, nn.data(), nn.size());
        std::remove(out.c_str());
        run(quote(dec) + " -i " + quote(nanf) + " -o " + quote(out) + " -m qpsk -f 1/2 2> " + quote(dlog));
        const std::string nan_log = slurp(dlog);
        std::printf("    file with three not-a-number samples, decoder said: %s", nan_log.c_str());
        CHECK(contains(nan_log, "Warning:") && contains(nan_log, "input sample") &&
              contains(nan_log, "valid number") && contains(nan_log, "Check the input file."),
              "a file with not-a-number samples: gw_decode prints one warning line with the count");
        std::remove(nanf.c_str());
    }
    {
        // Noise: nothing to acquire.
        const std::string noise = dir + "/cli_rt_noise.raw";
        std::mt19937 rng(12345);
        std::normal_distribution<float> nd(0.f, 0.2f);
        std::vector<float> v(2 * kRate);
        for (float& x : v) x = nd(rng);
        writeFloats(noise, v.data(), v.size());
        std::remove(out.c_str());
        const int rc = run(quote(dec) + " -i " + quote(noise) + " -o " + quote(out) +
                           " -m qpsk -f 1/2 2> " + quote(dlog));
        CHECK(rc != 0 && !fileExists(out) && contains(slurp(dlog), "no preamble was acquired"),
              "a file of noise: gw_decode exits nonzero, no preamble was acquired");
        std::remove(noise.c_str());
    }
    {
        // The layout of the earlier encoder: one preamble, then one
        // codeword per frame, no frame structure.
        const std::string old = dir + "/cli_rt_old.raw";
        OFDMParams ofdm = qcfg.ofdm;
        OFDMModulator om(ofdm);
        LDPCEncoder ldpc(FECRate::Rate_1_2, LDPCBlockSize::Short);
        std::mt19937 rng(7);
        ComplexBuf bb = om.generatePreamble();
        for (int c = 0; c < 4; ++c) {
            std::vector<uint8_t> bits(ldpc.codewordBytes());
            for (auto& b : bits) b = static_cast<uint8_t>(rng());
            ComplexBuf cw;
            om.modulateBits(bits.data(), ldpc.codewordBits(), cw);
            bb.insert(bb.end(), cw.begin(), cw.end());
        }
        const std::vector<float> pb = upconvert(bb);
        writeFloats(old, pb.data(), pb.size());
        std::remove(out.c_str());
        const int rc = run(quote(dec) + " -i " + quote(old) + " -o " + quote(out) +
                           " -m qpsk -f 1/2 2> " + quote(dlog));
        CHECK(rc != 0 && !fileExists(out) && contains(slurp(dlog), "older gw_encode"),
              "a file in the earlier one-codeword-per-frame layout is refused with a message");
        std::remove(old.c_str());
    }
    {
        // A file in the current layout whose length also satisfies the old
        // layout's divisibility test (the length is a hint, not a proof):
        // trailing silence, then leading silence plus trailing silence, each
        // sized so (length - old preamble) is a multiple of the old codeword.
        // Each must decode like the clean file, with no older-layout refusal.
        const OFDMParams ofdm = qcfg.ofdm;
        OFDMModulator om(ofdm);
        LDPCEncoder ldpc(FECRate::Rate_1_2, LDPCBlockSize::Short);
        const size_t bps_sym = om.bitsPerOFDMSymbol();
        const size_t sym_len = ofdm.symbolLength();
        const size_t old_cw  = ((ldpc.codewordBits() + bps_sym - 1) / bps_sym) * sym_len;
        const size_t old_pre = 10 * (static_cast<size_t>(ofdm.fft_size) / 4) + 2 * sym_len;
        CHECK(bps_sym > 0 && old_cw > 0, "old-layout geometry is available for the padding cases");

        std::remove(out.c_str());
        const int rc_ref = run(quote(dec) + " -i " + quote(good) + " -o " + quote(out) +
                               " -m qpsk -f 1/2 2> " + quote(dlog));
        std::vector<float> ref;
        wav::WavInfo info{};
        std::string err;
        const bool ref_ok = rc_ref == 0 && wav::readFloat(out, ref, info, &err);
        CHECK(ref_ok && !ref.empty(), "the clean QPSK 1/2 file decodes (reference for the padded files)");

        for (int variant = 0; variant < 2; ++variant) {
            const size_t lead = variant == 0 ? 0 : 3000;
            std::vector<float> v(lead, 0.f);
            v.insert(v.end(), good_pb.begin(), good_pb.end());
            // Trailing zeros, at least one, until the old test is satisfied.
            size_t pad = 1;
            while ((v.size() + pad - old_pre) % old_cw != 0) ++pad;
            v.resize(v.size() + pad, 0.f);
            const bool coincides = (v.size() - old_pre) % old_cw == 0;
            const std::string padded = dir + "/cli_rt_padded.raw";
            writeFloats(padded, v.data(), v.size());
            std::remove(out.c_str());
            const int rc = run(quote(dec) + " -i " + quote(padded) + " -o " + quote(out) +
                               " -m qpsk -f 1/2 2> " + quote(dlog));
            const std::string log = slurp(dlog);
            std::vector<float> pcm;
            const bool ok = rc == 0 && wav::readFloat(out, pcm, info, &err);
            char msg[240];
            std::snprintf(msg, sizeof(msg),
                "a current-layout file with %zu leading and %zu trailing silent samples, "
                "length %zu satisfying the old-layout divisibility: decodes, %zu audio samples "
                "(clean file %zu), no older-layout refusal", lead, pad, v.size(),
                ok ? pcm.size() : size_t(0), ref.size());
            CHECK(coincides && ok && !contains(log, "older gw_encode") && pcm.size() >= ref.size() * 9 / 10,
                  msg);
            std::remove(padded.c_str());
        }
    }

    // ---------------------------------------------------------------- 3
    std::printf("\n=== 3. interop: the tools add nothing to the format ===\n");
    {
        // (a) CarrierTx in this process -> file -> gw_decode.
        const CarrierLinkConfig cfg = toolConfig(kQpskHalf);
        const uint32_t bps = cli::fitOpusBps(carrierNetBitrate(cfg, kQpskHalf));
        OpusAudioEncoder oenc(toolOpus(bps));
        OpusAudioDecoder odec(toolOpus(32000));
        const std::vector<float> pcm_in = tonePcm(kFrames);
        std::vector<std::vector<uint8_t>> pkts_a;
        for (size_t f = 0; f < kFrames; ++f) {
            std::vector<uint8_t> p;
            oenc.encode(pcm_in.data() + f * kFrameSamps, p);
            pkts_a.push_back(std::move(p));
        }
        CarrierTx tx(cfg);
        ComplexBuf bb;
        for (const auto& p : pkts_a) {
            tx.push(0, p.data(), p.size());
            while (tx.queuedBytes() >= tx.framePayloadBytes()) tx.emitFrame(bb);
        }
        while (tx.queuedBytes() > 0) tx.emitFrame(bb);
        const std::vector<float> pb = upconvert(bb);
        const std::string mine = dir + "/cli_rt_mine.raw";
        writeFloats(mine, pb.data(), pb.size());
        std::remove(out.c_str());
        const int rc = run(quote(dec) + " -i " + quote(mine) + " -o " + quote(out) +
                           " -m qpsk -f 1/2 2> " + quote(dlog));
        std::vector<float> got;
        wav::WavInfo info{};
        std::string err;
        const bool read_ok = rc == 0 && wav::readFloat(out, got, info, &err);
        // What the same packets decode to here.
        std::vector<float> want;
        for (const auto& p : pkts_a) {
            std::vector<float> d;
            if (odec.decode(p.data(), p.size(), d) > 0)
                want.insert(want.end(), d.begin(), d.end());
        }
        bool same = read_ok && got.size() == want.size();
        double worst = 0.0;
        if (same)
            for (size_t i = 0; i < got.size(); ++i)
                worst = std::max(worst, std::fabs(static_cast<double>(got[i]) - want[i]));
        same = same && worst <= 1.5 / 32768.0;
        char msg[220];
        std::snprintf(msg, sizeof(msg),
            "CarrierTx baseband made here, decoded by gw_decode: exit %d, %zu samples "
            "(expect %zu), largest difference from the packets decoded here %.1e",
            rc, read_ok ? got.size() : size_t(0), want.size(), worst);
        CHECK(same, msg);
        const std::string log = slurp(dlog);
        char want_cw[80];
        std::snprintf(want_cw, sizeof(want_cw), "Frames: %llu, codewords accepted ",
                      static_cast<unsigned long long>(tx.stats().frames));
        CHECK(contains(log, want_cw), "gw_decode's summary counts every frame CarrierTx emitted");
        std::remove(mine.c_str());

        // (b) gw_encode file -> CarrierRx in this process.
        const std::string theirs = dir + "/cli_rt_theirs.raw";
        const int rc_e = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(theirs) +
                             " -m qpsk -f 1/2 -b " + std::to_string(bps) +
                             " --headless 2> " + quote(elog));
        std::vector<float> tp = readFloats(theirs);
        const float signal_bw = 2.f * 0.8f * std::min(kCenter, kRate / 2.f - kCenter);
        constexpr size_t kTaps = 65;
        tp.insert(tp.end(), (kTaps - 1) / 2, 0.f);
        IQDownconverter dn(kRate, kCenter, signal_bw * 0.5f, kTaps);
        ComplexBuf rb;
        dn.downconvert(tp.data(), tp.size(), rb);
        CarrierRx rx(cfg);
        std::vector<std::vector<uint8_t>> got_pkts;
        LinkPacket lp;
        for (size_t pos = 0; pos < rb.size(); pos += 4096) {
            rx.process(rb.data() + pos, std::min<size_t>(4096, rb.size() - pos));
            while (rx.pop(lp)) got_pkts.push_back(lp.data);
        }
        // The packets the same Opus configuration makes from the same WAV
        // samples (the encoder is deterministic).
        std::vector<float> wav_pcm;
        wav::WavInfo winfo{};
        std::string werr;
        std::vector<std::vector<uint8_t>> pkts;
        if (wav::readFloat(wav, wav_pcm, winfo, &werr)) {
            OpusAudioEncoder e2(toolOpus(bps));
            for (size_t f = 0; f + kFrameSamps <= wav_pcm.size(); f += kFrameSamps) {
                std::vector<uint8_t> p;
                e2.encode(wav_pcm.data() + f, p);
                pkts.push_back(std::move(p));
            }
        }
        const bool equal = rc_e == 0 && !pkts.empty() && got_pkts == pkts;
        std::snprintf(msg, sizeof(msg),
            "gw_encode file decoded by CarrierRx here: exit %d, %zu packets (expect %zu), "
            "byte-identical to the ones the same Opus encoder makes here: %s, %llu of %llu "
            "codewords accepted", rc_e, got_pkts.size(), pkts.size(), equal ? "yes" : "no",
            static_cast<unsigned long long>(rx.stats().codewords_ok),
            static_cast<unsigned long long>(rx.stats().codewords));
        CHECK(equal && rx.stats().codewords_ok == rx.stats().codewords &&
              rx.stats().locks_lost == 0, msg);
        std::remove(theirs.c_str());
    }

    // ---------------------------------------------------------------- pinned shape
    std::printf("\n=== A pinned frame shape through cli::makeCliLinkConfig ===\n");
    {
        const CarrierLinkConfig plain = toolConfig(kQpskHalf);
        const OFDMParams& ofdm = plain.ofdm;
        FrameParams pin;
        pin.profile_long_syms = static_cast<uint8_t>(plain.frame.preamble_long_syms + 1);
        pin.profile_symbols = static_cast<uint32_t>(plain.frame.symbols_per_frame + 3);
        CHECK(pin.profile_long_syms <= 16 && pin.profile_symbols <= maxFrameSymbolsOf(ofdm),
              "the pinned shape is within the limits");
        const CarrierLinkConfig pinned = cli::makeCliLinkConfig(ofdm, kQpskHalf, true, {}, pin);
        CHECK(pinned.frame.preamble_long_syms == pin.profile_long_syms &&
              pinned.frame.symbols_per_frame == pin.profile_symbols &&
              pinned.frame.pls_copies == plain.frame.pls_copies,
              "a pinned shape is the carrier's shape, the PLS copies stay derived");
        const CarrierLinkConfig same = cli::makeCliLinkConfig(ofdm, kQpskHalf, true, {}, FrameParams{});
        CHECK(same.frame.preamble_long_syms == plain.frame.preamble_long_syms &&
              same.frame.symbols_per_frame == plain.frame.symbols_per_frame &&
              linkPlanCheck(same.frame) == linkPlanCheck(plain.frame),
              "both fields at 0 give the shape the tools always built");
        FrameParams len_only;
        len_only.profile_symbols = pin.profile_symbols;
        const CarrierLinkConfig by_len = cli::makeCliLinkConfig(ofdm, kQpskHalf, true, {}, len_only);
        CHECK(by_len.frame.preamble_long_syms == plain.frame.preamble_long_syms &&
              by_len.frame.symbols_per_frame == pin.profile_symbols,
              "one field pinned leaves the other derived");
        FrameParams low;
        low.profile_symbols = 1;
        std::string said;
        try {
            (void)cli::makeCliLinkConfig(ofdm, kQpskHalf, true, {}, low);
        } catch (const std::invalid_argument& e) {
            said = e.what();
        }
        CHECK(contains(said, "Frame profile symbols is 1, below the ") &&
              contains(said, "Set it to 0 for automatic."),
              "a length below the need is refused with the sentence");
    }

    // ---------------------------------------------------------------- 6
    std::printf("\n=== 6. a declared mode set and a pinned frame shape through the tools ===\n");
    {
        // A GUI carrier that runs QPSK 1/2 and can fall back to BPSK 1/4 builds
        // one frame for both, longer than QPSK 1/2 alone gives, and may pin
        // the shape on top. The tools state the same with --declare,
        // --long-syms, --frame-symbols, or --plan.
        const int bpsk14 = linkModeFor(Modulation::BPSK, FECRate::Rate_1_4);
        CHECK(bpsk14 >= 0, "BPSK 1/4 is in the mode table");
        OFDMParams o;
        o.fft_size = 256;
        o.modulation = Modulation::QPSK;
        o.sample_rate = kRate;
        o.target_bw_hz = 2.f * 0.8f * std::min(kCenter, static_cast<float>(kRate) / 2.f - kCenter);
        const std::vector<uint8_t> two{static_cast<uint8_t>(kQpskHalf), static_cast<uint8_t>(bpsk14)};
        const LinkFrameProfile one_mode = linkFrameProfileFor(o, {static_cast<uint8_t>(kQpskHalf)}, cli::kFrameTargetS);
        const LinkFrameProfile both = linkFrameProfileFor(o, two, cli::kFrameTargetS);
        CHECK(both.symbols > one_mode.symbols || both.K != one_mode.K,
              "the declared pair gives another frame than QPSK 1/2 alone");
        const unsigned pin_k = both.K + 1;
        const unsigned pin_n = static_cast<unsigned>(both.symbols) + 4;
        const std::string flags = " --declare bpsk:1/4 --long-syms " + std::to_string(pin_k) +
                                  " --frame-symbols " + std::to_string(pin_n);
        const std::string wav3 = dir + "/cli_rt_tone3.wav";
        const std::string raw3 = dir + "/cli_rt_declared.raw";
        const std::string out3 = dir + "/cli_rt_declared.wav";
        const std::string plan = dir + "/cli_rt_plan.json";
        CHECK(writeToneWav(wav3, 60), "wrote a 60-frame tone WAV");
        const auto decodes = [&](const std::string& dec_flags) {
            std::remove(out3.c_str());
            const int rc = run(quote(dec) + " -i " + quote(raw3) + " -o " + quote(out3) +
                               " -m qpsk -f 1/2" + dec_flags + " 2> " + quote(dlog));
            std::vector<float> pcm;
            wav::WavInfo info{};
            std::string err;
            return rc == 0 && wav::readFloat(out3, pcm, info, &err) && pcm.size() == 60 * kFrameSamps;
        };
        std::remove(raw3.c_str());
        const int rc_e = run(quote(enc) + " -i " + quote(wav3) + " -o " + quote(raw3) +
                             " -m qpsk -f 1/2" + flags + " --headless 2> " + quote(elog));
        if (rc_e != 0) std::printf("    encoder said: %s", slurp(elog).c_str());
        CHECK(rc_e == 0 && fileExists(raw3), "gw_encode builds the declared, pinned carrier");
        CHECK(decodes(flags), "gw_decode with the same declared modes and pins decodes every frame");
        CHECK(!decodes(""), "gw_decode with no declaration builds another frame and decodes nothing");
        CHECK(!decodes(" --declare bpsk:1/4"), "declared modes without the pin do not decode a pinned sender");
        CHECK(!decodes(" --long-syms " + std::to_string(pin_k) + " --frame-symbols " + std::to_string(pin_n)),
              "the pin without the declared mode does not decode");

        // The same carrier from a configuration file: the pins are read by the
        // configuration reader, the declared mode is stated.
        AppState st;
        st.ofdm.modulation = Modulation::QPSK;
        st.frame.fec_rate = FECRate::Rate_1_2;
        st.frame.profile_long_syms = static_cast<uint8_t>(pin_k);
        st.frame.profile_symbols = pin_n;
        std::string why;
        {
            std::ofstream f(plan, std::ios::binary);
            f << serializeConfig(st);
        }
        std::remove(raw3.c_str());
        const int rc_p = run(quote(enc) + " -i " + quote(wav3) + " -o " + quote(raw3) +
                             " -m qpsk -f 1/2 --declare bpsk:1/4 --plan " + quote(plan) +
                             " --headless 2> " + quote(elog));
        if (rc_p != 0) std::printf("    encoder said: %s", slurp(elog).c_str());
        CHECK(rc_p == 0 && decodes(flags),
              "a frame built from --plan carries the pins the explicit options carry");
        CHECK(decodes(" --declare bpsk:1/4 --plan " + quote(plan)),
              "gw_decode with --plan decodes it too");
        // A flag on the line wins over the file.
        CHECK(!decodes(" --declare bpsk:1/4 --plan " + quote(plan) + " --long-syms " + std::to_string(pin_k + 1)),
              "--long-syms on the line wins over the plan's");

        // Refusals.
        const int r1 = run(quote(enc) + " -i " + quote(wav3) + " -o " + quote(raw3) +
                           " --long-syms 1 --headless 2> " + quote(elog));
        CHECK(r1 != 0 && contains(slurp(elog), "--long-syms"), "--long-syms 1 is refused naming the option");
        const int r2 = run(quote(enc) + " -i " + quote(wav3) + " -o " + quote(raw3) +
                           " --declare qam64:1/4 --headless 2> " + quote(elog));
        CHECK(r2 != 0 && contains(slurp(elog), "qam64:1/4"), "a mode the table lacks is refused, named");
        const int r3 = run(quote(enc) + " -i " + quote(wav3) + " -o " + quote(raw3) +
                           " --plan " + quote(dir + "/no_such_plan.json") + " --headless 2> " + quote(elog));
        CHECK(r3 != 0 && contains(slurp(elog), "cannot read the plan file"), "a missing plan file is refused");
        const int r4 = run(quote(enc) + " -i " + quote(wav3) + " -o " + quote(raw3) +
                           " -m qpsk -f 1/2 --frame-symbols 2 --headless 2> " + quote(elog));
        CHECK(r4 != 0 && contains(slurp(elog), "Frame profile symbols is 2, below the "),
              "a length below the need is refused with the validator's sentence");
        for (const auto& f : {wav3, raw3, out3, plan}) std::remove(f.c_str());
    }


    // ---- numeric options: one strict reader in all three tools ----
    // Digits only (a decimal point where the option is fractional), in range,
    // and the whole argument consumed. strtoul used to turn "-4294967040" into
    // 256 and skip leading spaces and a plus sign, so a tool encoded with an FFT
    // size the user never typed and exited 0.
    {
        // The reader itself.
        long long w = 0;
        double d = 0.0;
        CHECK(cli::parseWhole("64", 0, 100, w) && w == 64 && cli::parseWhole("0", 0, 100, w) &&
              cli::parseWhole("-1", -1, 100, w) && w == -1 && cli::parseWhole("4294967295", 0, 4294967295LL, w),
              "parseWhole reads digits, and a minus where the range is negative");
        CHECK(!cli::parseWhole("-4294967040", 0, 4294967295LL, w) && !cli::parseWhole("+64", 0, 100, w) &&
              !cli::parseWhole(" 64", 0, 100, w) && !cli::parseWhole("64 ", 0, 100, w) &&
              !cli::parseWhole("64x", 0, 100, w) && !cli::parseWhole("", 0, 100, w) &&
              !cli::parseWhole("-", -1, 100, w) && !cli::parseWhole("101", 0, 100, w) &&
              !cli::parseWhole("99999999999999999999", 0, 4294967295LL, w) &&
              !cli::parseWhole("1.0", 0, 100, w) && !cli::parseWhole("0x10", 0, 100, w),
              "parseWhole refuses a wrapped negative, a plus, spaces, trailing text, and out-of-range values");
        CHECK(cli::parseDecimal("12000", 0.0, false, 1e9, d) && d == 12000.0 &&
              cli::parseDecimal("12000.5", 0.0, false, 1e9, d) && d == 12000.5 &&
              cli::parseDecimal("-3.25", -1e9, false, 1e9, d) && d == -3.25,
              "parseDecimal reads digits with an optional decimal point");
        CHECK(!cli::parseDecimal("+5", 0.0, false, 1e9, d) && !cli::parseDecimal(" 5", 0.0, false, 1e9, d) &&
              !cli::parseDecimal("5 ", 0.0, false, 1e9, d) && !cli::parseDecimal("1e1", 0.0, false, 1e9, d) &&
              !cli::parseDecimal("nan", 0.0, false, 1e9, d) && !cli::parseDecimal("inf", 0.0, false, 1e9, d) &&
              !cli::parseDecimal("0x10", 0.0, false, 1e9, d) && !cli::parseDecimal("5.", 0.0, false, 1e9, d) &&
              !cli::parseDecimal(".5", 0.0, false, 1e9, d) && !cli::parseDecimal("-5", 0.0, false, 1e9, d) &&
              !cli::parseDecimal("0", 0.0, true, 1e9, d) && !cli::parseDecimal("2e9", 0.0, false, 1e9, d),
              "parseDecimal refuses a plus, spaces, an exponent, nan, inf, hex, a bare point, a sign it cannot take, and out-of-range values");

        std::string modem = enc;
        {
            const size_t at = modem.rfind("gw_encode");
            if (at != std::string::npos) modem.replace(at, 9, "gw_modem");
        }
        const std::string wavN = dir + "/cli_rt_num.wav";
        const std::string rawN = dir + "/cli_rt_num.raw";
        const std::string outN = dir + "/cli_rt_num_out.wav";
        CHECK(writeToneWav(wavN, 4), "wrote a short WAV for the option checks");
        CHECK(fileExists(modem), "gw_modem sits beside gw_encode");

        const std::vector<std::string> kWholeBad = {
            "-4294967040", "-4294967295", "-1", "+64", " 64", "64 ", "64x", "0x40", "6.4e1", "64.0",
            "", "99999999999999999999", "4294967296"};
        const std::vector<std::string> kDecimalBad = {
            "+5", " 5", "5 ", "5x", "1e1", "0x10", "nan", "inf", "-inf", "", ".", ".5", "5.", "--5", "-"};

        // `tool` is run with `fixed` and then the option; every value must be
        // refused with a nonzero exit, the option named, and no output written.
        auto allRefused = [&](const std::string& tool, const std::string& fixed, const std::string& opt,
                              const std::vector<std::string>& values, const std::string& made) {
            std::string accepted;
            for (const std::string& v : values) {
                std::remove(made.c_str());
                const int rc = run(quote(tool) + " " + fixed + " " + opt + " " + quote(v) +
                                   " 2> " + quote(elog));
                const std::string log = slurp(elog);
                if (rc == 0 || !contains(log, opt.c_str()) || (!made.empty() && fileExists(made)))
                    accepted += " [" + v + "] exit " + std::to_string(rc);
            }
            const std::string msg = tool.substr(tool.find_last_of("/\\") + 1) + " " + opt +
                                    " refuses " + std::to_string(values.size()) + " bad values" +
                                    (accepted.empty() ? "" : ", but took:" + accepted);
            CHECK(accepted.empty(), msg.c_str());
        };
        auto plus = [](std::vector<std::string> a, const std::vector<std::string>& b) {
            a.insert(a.end(), b.begin(), b.end());
            return a;
        };
        const std::string encFixed = "-i " + quote(wavN) + " -o " + quote(rawN) + " --headless";
        const std::string decFixed = "-i " + quote(wavN) + " -o " + quote(outN);
        for (const char* o : {"-F", "-s", "-b", "--long-syms", "--frame-symbols", "--carrier"})
            allRefused(enc, encFixed, o, kWholeBad, rawN);
        allRefused(enc, encFixed, "-c", plus(kDecimalBad, {"-12000"}), rawN);
        for (const char* o : {"-F", "-s", "--long-syms", "--frame-symbols", "--carrier"})
            allRefused(dec, decFixed, o, kWholeBad, outN);
        allRefused(dec, decFixed, "-c", plus(kDecimalBad, {"-12000"}), outN);

        const std::string modemFixed = "-d 1";
        for (const char* o : {"-F", "-s", "--long-syms", "--frame-symbols", "--carrier",
                              "--slip", "--max-lock-losses"})
            allRefused(modem, modemFixed, o, kWholeBad, "");
        allRefused(modem, "", "-d", plus(kWholeBad, {"0"}), "");
        for (const char* o : {"--pb", "--cap"})
            allRefused(modem, modemFixed, o,
                       {"-2", "+1", " 1", "1x", "1.5", "", "-4294967295", "99999999999", "0x1"}, "");
        for (const char* o : {"-c", "--bw", "--tone", "--min-accepted", "--min-received"})
            allRefused(modem, modemFixed, o, plus(kDecimalBad, {"-5"}), "");
        allRefused(modem, modemFixed, "--snr", kDecimalBad, "");
        allRefused(modem, modemFixed, "--min-accepted", {"100.5", "101"}, "");
        allRefused(modem, modemFixed, "--min-received", {"100.5", "101"}, "");
        allRefused(modem, modemFixed, "--bw", {"0", "0.0"}, "");
        allRefused(modem, modemFixed, "--tone", {"0", "24000", "30000"}, "");

        // The same values still work when they are written plainly.
        const int rc_ok = run(quote(enc) + " " + encFixed + " -F 256 -s 48000 -c 12000.0 2> " + quote(elog));
        CHECK(rc_ok == 0 && fileExists(rawN), "gw_encode takes -F 256 -s 48000 -c 12000.0");
        const int rc_dec = run(quote(dec) + " -i " + quote(rawN) + " -o " + quote(outN) +
                               " -F 256 -s 48000 -c 12000.0 2> " + quote(dlog));
        CHECK(rc_dec == 0 && fileExists(outN), "gw_decode takes the same numbers");
        for (const auto& f : {wavN, rawN, outN}) std::remove(f.c_str());
    }

    for (const auto& f : {wav, wav2, raw, good, out, elog, dlog})
        std::remove(f.c_str());
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
