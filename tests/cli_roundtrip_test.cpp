/**
 * @file cli_roundtrip_test.cpp
 * @brief gw_encode -> gw_decode at every mode the tools accept, the failure
 *        exits, and the proof that the tools add nothing to the format.
 *
 * gw_encode, gw_decode and gw_modem all send and receive through
 * gw::CarrierTx / gw::CarrierRx on the stream air interface. This test runs
 * the real executables, in three parts:
 *
 *  modes   Every -m/-f pair the tools accept goes through gw_encode and
 *          gw_decode (FFT 256, 48 kHz, 12 kHz center: the tools' defaults) and
 *          comes back whole. A mode too slow for Opus at 6000 bps is refused
 *          by gw_encode; which those are comes from carrierNetBitrate. Then
 *          other plans: FFT 512 at 96 kHz, an 8 kHz SSB carrier, FFT 64 (too
 *          few pilots), and a two-carrier plan file.
 *  cuts    Mode 48, mode 12, and 1024-QAM 3/4 on the SSB and default plans,
 *          from a CarrierTx in this process (the slow modes cannot carry
 *          Opus in real time): gw_decode gives every packet of the whole file,
 *          and of a file cut at the front or the back every packet that begins
 *          after the first preamble left and ends before the cut.
 *  rest    Refusals, failure exits, damaged files, interop in both
 *          directions, the declared modes and the preamble pin, and the
 *          numeric options of the three tools.
 *
 * Usage (from ctest): cli_roundtrip_test <gw_encode> <gw_decode> <work dir> [modes|cuts|rest]
 * Exits non-zero if any assertion fails.
 */

#include "types.hpp"
#include "ofdm.hpp"
#include "ldpc.hpp"
#include "link_modes.hpp"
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
#include <utility>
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
                             float center = kCenter,
                             AirPreambles how = kCarrierPreamblesDefault) {
    OFDMParams ofdm;
    ofdm.fft_size     = static_cast<uint16_t>(fft);
    ofdm.modulation   = Modulation::QPSK;
    ofdm.sample_rate  = sr;
    const float nyq   = static_cast<float>(sr) / 2.f;
    ofdm.target_bw_hz = 2.f * 0.8f * std::min(center, nyq - center);
    FrameParams frame;
    frame.preambles = how;
    return cli::makeCliStreamConfig(ofdm, mode, true, {}, frame);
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

// Every frame the queue still needs, and as many as gw_encode sends at the
// least, then its closing silence.
void finish(CarrierTx& tx, const CarrierLinkConfig& cfg, ComplexBuf& bb) {
    while (tx.queuedBytes() > 0 || tx.framesUntilSent() > 0 ||
           tx.stats().frames < kAirAcquireMinFrames + 1)
        tx.emitFrame(bb);
    bb.insert(bb.end(), cli::cliTailSamples(cfg), ComplexSample(0.f, 0.f));
}

// The receiver gw_decode runs, over a passband file held in memory: the
// packets in order, and with `frame_of` the number of frames cut when each
// packet came out (one frame a call).
std::vector<std::vector<uint8_t>> receive(const CarrierLinkConfig& cfg, std::vector<float> pb,
                                          uint32_t sr, float center,
                                          std::vector<uint64_t>* frame_of = nullptr,
                                          CarrierRxStats* stats = nullptr) {
    pb.insert(pb.end(), (cli::kCliDownTaps - 1) / 2, 0.f);
    IQDownconverter dn(sr, center, cfg.ofdm.target_bw_hz * cli::kCliDownCutoff, cli::kCliDownTaps);
    ComplexBuf bb;
    dn.downconvert(pb.data(), pb.size(), bb);
    CarrierRx rx(cfg);
    std::vector<std::vector<uint8_t>> got;
    LinkPacket p;
    size_t pos = 0;
    for (;;) {
        const size_t n = std::min<size_t>(512, bb.size() - pos);
        const uint64_t before = rx.stats().frames;
        rx.process(bb.data() + pos, n, 1);
        pos += n;
        while (rx.pop(p)) {
            got.push_back(p.data);
            if (frame_of) frame_of->push_back(rx.stats().frames);
        }
        (void)rx.takeFrames();
        if (n == 0 && rx.stats().frames == before) break;
    }
    if (stats) *stats = rx.stats();
    return got;
}

// Whether `part` stands in `whole` as one unbroken run; `at` gets its start.
bool isRun(const std::vector<std::vector<uint8_t>>& whole,
           const std::vector<std::vector<uint8_t>>& part, size_t& at) {
    const auto it = std::search(whole.begin(), whole.end(), part.begin(), part.end());
    at = static_cast<size_t>(it - whole.begin());
    return !part.empty() && it != whole.end();
}

// One plan and mode: a file of `count` different Opus packets made here,
// decoded by gw_decode whole, without its front, and without its back.
void cutCase(const std::string& dec, const std::string& dir, const char* plan_name,
             uint32_t fft, uint32_t sr, float center, int mode, size_t count) {
    const LinkMode* m = linkMode(static_cast<uint8_t>(mode));
    const std::string tag = std::string(plan_name) + ", mode " + std::to_string(mode) + " (" +
                            cli::modToken(m->mod) + " " + cli::fecToken(m->rate) + ")";
    const std::string flags = std::string(" -m ") + cli::modToken(m->mod) + " -f " +
                              cli::fecToken(m->rate) + " -F " + std::to_string(fft) + " -s " +
                              std::to_string(sr) + " -c " + std::to_string(static_cast<int>(center));
    const std::string raw = dir + "/cli_rt_cut.raw", out = dir + "/cli_rt_cut.wav",
                      log = dir + "/cli_rt_cut.log";
    const CarrierLinkConfig cfg = toolConfig(mode, fft, sr, center, AirPreambles::Cadence);
    const size_t P = carrierPreambleSamples(cfg), F = carrierFrameSamples(cfg);
    const size_t every = cfg.air.preamble_every_frames;
    // Where the preamble before frame n (a multiple of the cadence) starts.
    const auto preambleAt = [&](size_t n) { return n * F + n / every * P; };

    // A rising tone, so no two packets are alike.
    OpusAudioEncoder oenc(toolOpus(8000));
    std::vector<std::vector<uint8_t>> sent;
    double phase = 0.0;
    for (size_t k = 0; k < count; ++k) {
        std::vector<float> pcm(kFrameSamps);
        for (float& x : pcm) {
            phase += 2.0 * M_PI * (200.0 + 7.0 * static_cast<double>(k % 500)) / kRate;
            x = 0.5f * static_cast<float>(std::sin(phase));
        }
        sent.emplace_back();
        oenc.encode(pcm.data(), sent.back());
    }
    // `begin[k]`: the frame that took the first byte of packet k from the queue.
    CarrierTx tx(cfg);
    ComplexBuf bb;
    std::vector<size_t> start, begin;
    size_t pushed = 0, next = 0;
    const auto emit = [&] {
        const uint64_t f = tx.stats().frames;
        tx.emitFrame(bb);
        const size_t pulled = pushed - tx.queuedBytes();
        while (begin.size() < start.size() && start[begin.size()] < pulled)
            begin.push_back(static_cast<size_t>(f));
    };
    while (next < sent.size() || tx.queuedBytes() > 0) {
        while (next < sent.size() && tx.queuedBytes() <= tx.framePayloadBytes()) {
            const size_t q = tx.queuedBytes();
            if (!tx.push(0, sent[next].data(), sent[next].size())) break;
            start.push_back(pushed);
            pushed += tx.queuedBytes() - q;
            ++next;
        }
        emit();
    }
    finish(tx, cfg, bb);
    const std::vector<float> pb = upconvert(bb, sr, center);

    std::vector<uint64_t> done;   // frames cut when each packet came out
    const auto whole = receive(cfg, pb, sr, center, &done);
    CHECK(whole == sent && begin.size() == sent.size(),
          (tag + ": the receiver gives all " + std::to_string(count) + " packets of the file").c_str());
    if (whole != sent || begin.size() != sent.size()) return;

    // Run gw_decode on a part of the file and compare with what `got`, the
    // same receiver here, gives of it.
    const auto decodes = [&](size_t from, size_t to, const std::vector<std::vector<uint8_t>>& got,
                             std::string& said) {
        writeFloats(raw, pb.data() + from, to - from);
        std::remove(out.c_str());
        const int rc = run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) + flags +
                           " 2> " + quote(log));
        said = slurp(log);
        std::vector<float> pcm, want;
        wav::WavInfo info{};
        std::string err;
        if (rc != 0 || !wav::readFloat(out, pcm, info, &err)) return false;
        OpusAudioDecoder odec(toolOpus(32000));
        for (const auto& p : got) {
            std::vector<float> d;
            if (odec.decode(p.data(), p.size(), d) > 0) want.insert(want.end(), d.begin(), d.end());
        }
        if (pcm.size() != want.size()) return false;
        for (size_t i = 0; i < pcm.size(); ++i)
            if (std::fabs(pcm[i] - want[i]) > 1.5f / 32768.f) return false;
        return contains(said, (" packets " + std::to_string(got.size()) + ",").c_str());
    };
    std::string said;
    CHECK(decodes(0, pb.size(), sent, said) && !contains(said, "Warning"),
          (tag + ": gw_decode gives the whole file, with no warning").c_str());
    if (g_failed) std::printf("    %s", said.c_str());

    // The front cut off inside a frame: the first preamble left is the one
    // before frame `first`.
    const size_t frames = static_cast<size_t>(tx.stats().frames);
    const size_t first = ((frames / 4) / every + 1) * every;
    const size_t from = preambleAt(first) - (every > 1 ? F + F / 2 : F / 2);
    const auto back = receive(cfg, std::vector<float>(pb.begin() + static_cast<std::ptrdiff_t>(from),
                                                      pb.end()), sr, center);
    size_t at = 0;
    size_t want_from = 0;
    while (want_from < begin.size() && begin[want_from] < first) ++want_from;
    const bool run_b = isRun(sent, back, at);
    char msg[260];
    std::snprintf(msg, sizeof(msg),
        "%s, front cut: packets %zu on begin after the first preamble left, gw_decode gives %zu to %zu",
        tag.c_str(), want_from, at, at + back.size());
    CHECK(run_b && want_from < sent.size() && at <= want_from && at + back.size() == sent.size() &&
          decodes(from, pb.size(), back, said), msg);

    // The back cut off inside a frame: `full` whole frames are left.
    const size_t full = frames * 2 / 3;
    const size_t to = full * F + ((full + every) / every) * P + F / 2;
    const auto front = receive(cfg, std::vector<float>(pb.begin(), pb.begin() +
                                   static_cast<std::ptrdiff_t>(to)), sr, center);
    size_t want_to = 0;
    while (want_to < done.size() && done[want_to] <= full) ++want_to;
    const bool run_f = isRun(sent, front, at);
    std::snprintf(msg, sizeof(msg),
        "%s, back cut after %zu whole frames: %zu packets end before it, gw_decode gives %zu",
        tag.c_str(), full, want_to, front.size());
    CHECK(run_f && at == 0 && want_to > 0 && front.size() >= want_to && decodes(0, to, front, said), msg);
    std::remove(raw.c_str());
    std::remove(out.c_str());
    std::remove(log.c_str());
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: cli_roundtrip_test <gw_encode> <gw_decode> <work dir>\n");
        return 2;
    }
    const std::string enc = argv[1], dec = argv[2], dir = argv[3];
    const std::string part = argc > 4 ? argv[4] : "";
    const auto wants = [&](const char* p) { return part.empty() || part == p; };
    if (!wants("modes") && !wants("cuts") && !wants("rest")) {
        std::fprintf(stderr, "unknown part '%s'\n", part.c_str());
        return 2;
    }

    // The parts may run at the same time: each has its own file names.
    const std::string pre  = dir + "/cli_rt_" + part;
    const std::string wav  = pre + "_tone.wav";
    const std::string raw  = pre + "_tone.raw";
    const std::string out  = pre + "_out.wav";
    const std::string elog = pre + "_enc.log";
    const std::string dlog = pre + "_dec.log";
    CHECK(linkMode(kQpskHalf) && linkMode(kQpskHalf)->mod == Modulation::QPSK &&
          linkMode(kQpskHalf)->rate == FECRate::Rate_1_2,
          "mode 8 is QPSK 1/2 (the tests below lean on it)");
    CHECK(writeToneWav(wav, kFrames), "wrote a 20-frame 16-bit mono 48 kHz tone WAV");

    if (wants("modes")) {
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
    {
        // An SSB carrier: 8 kHz, 300 to 2700 Hz. 1024-QAM needs the outer
        // carriers flat through the down-converter.
        const std::string wav_long = pre + "_long.wav";
        CHECK(writeToneWav(wav_long, 2000), "wrote a 40 s tone WAV");
        const std::string flags = " -m qam1024 -f 3/4 -F 256 -s 8000 -c 1500";
        const int rc_e = run(quote(enc) + " -i " + quote(wav_long) + " -o " + quote(raw) + flags +
                             " --headless 2> " + quote(elog));
        std::remove(out.c_str());
        const int rc_d = run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) + flags +
                             " 2> " + quote(dlog));
        std::vector<float> pcm;
        wav::WavInfo info{};
        std::string err;
        const bool ok = rc_e == 0 && rc_d == 0 && wav::readFloat(out, pcm, info, &err) &&
                        pcm.size() == 2000 * kFrameSamps;
        if (!ok) std::printf("    encoder said: %s    decoder said: %s",
                             slurp(elog).c_str(), slurp(dlog).c_str());
        CHECK(ok, "1024-QAM 3/4 on an 8 kHz SSB carrier: 40 s come back whole, every codeword accepted");
        std::remove(wav_long.c_str());
    }
    {
        // Four packets: fewer frames than a receiver tunes in with, unless
        // gw_encode fills the file up. Both tools refuse FFT 64.
        CHECK(writeToneWav(wav, 4), "wrote a 4-frame tone WAV");
        const int rc_e = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(raw) +
                             " -m qam1024 -f 3/4 --headless 2> " + quote(elog));
        std::remove(out.c_str());
        const int rc_d = run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) +
                             " -m qam1024 -f 3/4 2> " + quote(dlog));
        std::vector<float> pcm;
        wav::WavInfo info{};
        std::string err;
        CHECK(rc_e == 0 && rc_d == 0 && wav::readFloat(out, pcm, info, &err) &&
              pcm.size() == 4 * kFrameSamps, "a file of four packets decodes whole");
        std::remove(out.c_str());
        const int r1 = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(out) +
                           " -F 64 -m qpsk -f 1/2 --headless 2> " + quote(elog));
        const int r2 = run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) +
                           " -F 64 -m qpsk -f 1/2 2> " + quote(dlog));
        CHECK(r1 == 1 && r2 == 1 && !fileExists(out) && contains(slurp(elog), "pilots") &&
              contains(slurp(dlog), "pilots"),
              "-F 64 has too few pilots for the stream: both tools exit 1 and say so");
        std::remove(out.c_str());
        const std::string close = " -F 64 -m qpsk -f 1/2 --pilot-spacing 4 ";
        const int e4 = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(raw) + close +
                           "--headless 2> " + quote(elog));
        const int d4 = run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) + close + "2> " + quote(dlog));
        CHECK(e4 == 1 && d4 == 1 && !fileExists(out) && contains(slurp(elog), "81 symbols") &&
                  contains(slurp(dlog), "81 symbols"),
              "-F 64 with --pilot-spacing 4: the frame is longer than the pilot word covers, and both say so");
        const std::string wide = " -F 256 -m qpsk -f 1/2 --pilot-spacing 4 ";
        const int e5 = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(raw) + wide +
                           "--headless 2> " + quote(elog));
        const int d5 = run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) + wide + "2> " + quote(dlog));
        CHECK(e5 == 0 && d5 == 0 && fileExists(out), "--pilot-spacing 4 at both ends: the file comes back");
    }
    {
        // A two-carrier plan file: carrier 2's pinned preamble and mode.
        const std::string plan = pre + "_plan2.json";
        AppState st;
        st.carrier2.enabled = true;
        st.modem.sample_rate = 192000;
        st.modem.center_freq = 20000.f;
        st.carrier2.center_hz = 60000.0;
        st.carrier2.ofdm = st.ofdm;
        st.carrier2.frame = st.frame;
        st.carrier2.frame.profile_long_syms = 4;
        {
            std::ofstream f(plan, std::ios::binary);
            f << serializeConfig(st);
        }
        const auto trip = [&](const std::string& ef, const std::string& df) {
            std::remove(raw.c_str());
            std::remove(out.c_str());
            return run(quote(enc) + " -i " + quote(wav) + " -o " + quote(raw) + ef +
                       " --headless 2> " + quote(elog)) == 0 &&
                   run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) + df +
                       " 2> " + quote(dlog)) == 0;
        };
        const std::string two = " --plan " + quote(plan) + " --carrier 2";
        const bool both = trip(two, two);
        if (!both) std::printf("    encoder said: %s    decoder said: %s",
                               slurp(elog).c_str(), slurp(dlog).c_str());
        CHECK(both, "a two-carrier plan file with --carrier 2: both tools run it");
        CHECK(trip(two, " --long-syms 4"), "it is carrier 2's preamble of 4 long symbols");
        CHECK(!trip(two, " --plan " + quote(plan) + " --carrier 1 --no-pilot-search"),
              "carrier 1 of the same file has another preamble and decodes nothing at preambles alone");
        std::remove(plan.c_str());
    }
    }

    if (wants("cuts")) {
        std::printf("\n=== cut files: mode 48, mode 12, and 1024-QAM on SSB and the default plan ===\n");
        const int m1024 = linkModeFor(Modulation::QAM1024, FECRate::Rate_3_4);
        cutCase(dec, dir, "SSB", 256, 8000, 1500.f, 48, 150);
        cutCase(dec, dir, "SSB", 256, 8000, 1500.f, 12, 600);
        cutCase(dec, dir, "SSB", 256, 8000, 1500.f, m1024, 2000);
        cutCase(dec, dir, "default", 256, kRate, kCenter, 48, 600);
        cutCase(dec, dir, "default", 256, kRate, kCenter, 12, 1500);
        cutCase(dec, dir, "default", 256, kRate, kCenter, m1024, 2000);
    }

    if (wants("rest")) {
    CHECK(writeToneWav(wav, kFrames), "wrote a 20-frame tone WAV");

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
    const std::string wav2 = pre + "_tone2.wav";
    const std::string good = pre + "_good.raw";
    const size_t opus_frames2 = 300;   // 6 s
    CHECK(writeToneWav(wav2, opus_frames2), "wrote a 300-frame tone WAV");
    const int rc_g = run(quote(enc) + " -i " + quote(wav2) + " -o " + quote(good) +
                         " -m qpsk -f 1/2 --preambles cadence --headless 2> " + quote(elog));
    const std::vector<float> good_pb = readFloats(good);
    const CarrierLinkConfig qcfg = toolConfig(kQpskHalf, 256, kRate, kCenter, AirPreambles::Cadence);
    const size_t P = carrierPreambleSamples(qcfg), F = carrierFrameSamples(qcfg);
    const size_t every = qcfg.air.preamble_every_frames;
    CHECK(rc_g == 0 && good_pb.size() > P + 20 * F,
          "gw_encode wrote a QPSK 1/2 file of more than 20 frames");
    if (good_pb.size() > P + 20 * F) {
        // Without its first preamble the file is decoded from before the next
        // one, and with --no-pilot-search from that one.
        const std::string late = pre + "_late.raw";
        writeFloats(late, good_pb.data() + P, good_pb.size() - P);
        long frames[2] = {0, 0};
        for (int search = 0; search < 2; ++search) {
            std::remove(out.c_str());
            const int rc = run(quote(dec) + " -i " + quote(late) + " -o " + quote(out) + " -m qpsk -f 1/2" +
                               (search ? "" : " --no-pilot-search") + " 2> " + quote(dlog));
            const std::string log = slurp(dlog);
            const size_t at = log.find("Frames: ");
            if (rc == 0 && at != std::string::npos) frames[search] = std::atol(log.c_str() + at + 8);
        }
        std::printf("    cut after the first preamble: %ld frames, %ld with --no-pilot-search\n", frames[1], frames[0]);
        CHECK(frames[0] > 0 && frames[1] > frames[0],
              "gw_decode decodes frames ahead of the first preamble it has");
        std::remove(late.c_str());
    }
    {
        // The layout: whole frames, the preambles before them, and one symbol of silence.
        const size_t tail = cli::cliTailSamples(qcfg);
        bool fits = false;
        for (size_t nf = 1; nf < 10000 && !fits; ++nf)
            fits = (nf + every - 1) / every * P + nf * F + tail == good_pb.size();
        bool silent = good_pb.size() > tail;
        for (size_t i = 0; silent && i < tail; ++i) silent = good_pb[good_pb.size() - 1 - i] == 0.f;
        CHECK(fits && silent,
              "the file is whole frames with their preambles, then one OFDM symbol of silence");
    }
    {
        // Cut off before the receiver can have tuned in: nothing to decode.
        const std::string cut = pre + "_cut.raw";
        writeFloats(cut, good_pb.data(), P + 2 * F);
        std::remove(out.c_str());
        const int rc = run(quote(dec) + " -i " + quote(cut) + " -o " + quote(out) +
                           " -m qpsk -f 1/2 2> " + quote(dlog));
        const std::string log = slurp(dlog);
        CHECK(rc == 3 && !fileExists(out) && contains(log, "ended before the receiver could tune in"),
              "a file of two frames: gw_decode exits 3 and says it ended before it could tune in");
        // Cut off inside a later frame: what is there still decodes.
        writeFloats(cut, good_pb.data(), 2 * P + 7 * F + F / 2);
        std::remove(out.c_str());
        const int rc2 = run(quote(dec) + " -i " + quote(cut) + " -o " + quote(out) +
                            " -m qpsk -f 1/2 2> " + quote(dlog));
        std::vector<float> pcm;
        wav::WavInfo info{};
        std::string err;
        const bool read_ok = rc2 == 0 && wav::readFloat(out, pcm, info, &err);
        CHECK(rc2 == 0 && read_ok && !pcm.empty() && pcm.size() < opus_frames2 * kFrameSamps &&
              contains(slurp(dlog), "not a whole number of frames"),
              "a file cut off in a later frame: decodes what is there, with a warning");
        std::remove(cut.c_str());
    }
    {
        // Exit status 5 (and the counts) when the WAV is written but some
        // codewords failed. Gate: the clean file exits 0 with every codeword
        // accepted; the same file with two frames drowned in noise exits 5,
        // names how many codewords failed, and still writes the WAV.
        const std::string bad = pre + "_damaged.raw";
        std::remove(out.c_str());
        const int rc_clean = run(quote(dec) + " -i " + quote(good) + " -o " + quote(out) +
                                 " -m qpsk -f 1/2 2> " + quote(dlog));
        const std::string clean_log = slurp(dlog);
        CHECK(rc_clean == 0 && fileExists(out) && !contains(clean_log, "incomplete decode"),
              "a clean file: gw_decode exits 0 and reports no incomplete decode");

        std::vector<float> dmg = good_pb;
        std::mt19937 rng(99);
        std::normal_distribution<float> nd(0.f, 3.0f);
        for (size_t i = 3 * P + 10 * F; i < 3 * P + 14 * F && i < dmg.size(); ++i) dmg[i] += nd(rng);
        writeFloats(bad, dmg.data(), dmg.size());
        std::remove(out.c_str());
        const int rc_bad = run(quote(dec) + " -i " + quote(bad) + " -o " + quote(out) +
                               " -m qpsk -f 1/2 2> " + quote(dlog));
        const std::string bad_log = slurp(dlog);
        std::printf("    damaged file, decoder said: %s", bad_log.c_str());
        CHECK(rc_bad == 5 && fileExists(out) && contains(bad_log, "incomplete decode") &&
              contains(bad_log, "codewords failed"),
              "four frames drowned in noise: gw_decode exits 5, prints the counts, writes the WAV");
        std::remove(bad.c_str());

        // Not-a-number samples in the file: the receiver removes them and the
        // decoder says so on standard error, with the count. The clean file
        // above said nothing of the kind.
        CHECK(!contains(clean_log, "valid number"), "a clean file: no warning about input samples");
        const std::string nanf = pre + "_nan.raw";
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
        const std::string noise = pre + "_noise.raw";
        std::mt19937 rng(12345);
        std::normal_distribution<float> nd(0.f, 0.2f);
        std::vector<float> v(2 * kRate);
        for (float& x : v) x = nd(rng);
        writeFloats(noise, v.data(), v.size());
        std::remove(out.c_str());
        const int rc = run(quote(dec) + " -i " + quote(noise) + " -o " + quote(out) +
                           " -m qpsk -f 1/2 2> " + quote(dlog));
        CHECK(rc != 0 && !fileExists(out) && contains(slurp(dlog), "no signal was acquired"),
              "a file of noise: gw_decode exits nonzero, no signal was acquired");
        const int rc_s = run(quote(dec) + " -i " + quote(noise) + " -o " + quote(out) +
                             " -m qpsk -f 1/2 --no-pilot-search 2> " + quote(dlog));
        CHECK(rc_s != 0 && !fileExists(out) && contains(slurp(dlog), "no preamble was acquired"),
              "the same with --no-pilot-search: no preamble was acquired");
        std::remove(noise.c_str());
    }
    {
        // A file that is not the stream: one preamble, then codewords with no
        // frame structure (what an early gw_encode wrote).
        const std::string old = pre + "_old.raw";
        OFDMModulator om(qcfg.ofdm);
        LDPCEncoder ldpc(FECRate::Rate_1_2, LDPCBlockSize::Short);
        std::mt19937 rng(7);
        ComplexBuf bb = om.generatePreamble();
        for (int c = 0; c < 40; ++c) {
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
        const std::string log = slurp(dlog);
        std::printf("    decoder said: %s", log.c_str());
        CHECK(rc == 3 && !fileExists(out) && contains(log, "Error:") && contains(log, "preamble"),
              "a file without the stream's frames: gw_decode exits 3 with a message");
        std::remove(old.c_str());
    }
    {
        // Silence before and after the transmission, less than a frame each.
        std::vector<float> v(3000, 0.f);
        v.insert(v.end(), good_pb.begin(), good_pb.end());
        v.insert(v.end(), 3000, 0.f);
        const std::string padded = pre + "_padded.raw";
        writeFloats(padded, v.data(), v.size());
        std::remove(out.c_str());
        const int rc = run(quote(dec) + " -i " + quote(padded) + " -o " + quote(out) +
                           " -m qpsk -f 1/2 2> " + quote(dlog));
        std::vector<float> pcm;
        wav::WavInfo info{};
        std::string err;
        CHECK(rc == 0 && wav::readFloat(out, pcm, info, &err) && pcm.size() == opus_frames2 * kFrameSamps,
              "a file with silence before and after it decodes whole");
        std::remove(padded.c_str());
    }
    {
        // Silence long enough after the transmission for the receiver to give
        // the signal up: the audio is whole, and so is the exit status. With the
        // transmission sent again after that silence there is a gap to report.
        const size_t quiet = 30 * carrierFrameSamples(qcfg);
        for (const bool again : {false, true}) {
            std::vector<float> v(good_pb.begin(), good_pb.end());
            v.insert(v.end(), quiet, 0.f);
            if (again) v.insert(v.end(), good_pb.begin(), good_pb.end());
            const std::string longer = pre + (again ? "_twice.raw" : "_longer.raw");
            writeFloats(longer, v.data(), v.size());
            std::remove(out.c_str());
            const int rc = run(quote(dec) + " -i " + quote(longer) + " -o " + quote(out) +
                               " -m qpsk -f 1/2 2> " + quote(dlog));
            const std::string log = slurp(dlog);
            std::vector<float> pcm;
            wav::WavInfo info{};
            std::string err;
            const bool read = wav::readFloat(out, pcm, info, &err);
            std::printf("    decoder said: %s", log.c_str());
            if (again)
                CHECK(rc == 5 && read && contains(log, "the audio has gaps"),
                      "two transmissions with a long silence between them: exit 5, the gap reported");
            else
                CHECK(rc == 0 && read && pcm.size() == opus_frames2 * kFrameSamps && contains(log, "the signal ends before"),
                      "a file that goes on long after its signal: exit 0, all of the audio, and a note");
            std::remove(longer.c_str());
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
        finish(tx, cfg, bb);
        const std::vector<float> pb = upconvert(bb);
        const std::string mine = pre + "_mine.raw";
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
        const std::string theirs = pre + "_theirs.raw";
        const int rc_e = run(quote(enc) + " -i " + quote(wav) + " -o " + quote(theirs) +
                             " -m qpsk -f 1/2 -b " + std::to_string(bps) +
                             " --headless 2> " + quote(elog));
        CarrierRxStats rs;
        const std::vector<std::vector<uint8_t>> got_pkts =
            receive(cfg, readFloats(theirs), kRate, kCenter, nullptr, &rs);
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
            static_cast<unsigned long long>(rs.codewords_ok),
            static_cast<unsigned long long>(rs.codewords));
        CHECK(equal && rs.codewords_ok == rs.codewords && rs.locks_lost == 0, msg);
        std::remove(theirs.c_str());
    }

    // ---------------------------------------------------------------- --preambles
    std::printf("\n=== --preambles: the three settings ===\n");
    {
        cli::FrameOptions fo;
        std::string err;
        CHECK(cli::isFrameOption("--preambles") && fo.frame.preambles == AirPreambles::Beacon,
              "--preambles is an option, and the beacon is what is sent without it");
        const std::pair<const char*, AirPreambles> values[] = {{"beacon", AirPreambles::Beacon},
                                                               {"cadence", AirPreambles::Cadence},
                                                               {"none", AirPreambles::None}};
        for (const auto& v : values)
            CHECK(cli::parseFrameOption("--preambles", v.first, fo, err) && fo.frame.preambles == v.second,
                  (std::string("--preambles ") + v.first + " parses").c_str());
        CHECK(!cli::parseFrameOption("--preambles", "often", fo, err) && fo.frame.preambles == AirPreambles::None &&
              contains(err, "--preambles") && contains(err, "often"),
              "another value is refused, naming the option and the value, and changes nothing");

        const std::string file = pre + "_preambles.raw";
        const size_t tail = cli::cliTailSamples(toolConfig(kQpskHalf));
        for (const auto& v : values) {
            const CarrierLinkConfig c = toolConfig(kQpskHalf, 256, kRate, kCenter, v.second);
            std::remove(file.c_str());
            std::remove(out.c_str());
            const int re = run(quote(enc) + " -i " + quote(wav2) + " -o " + quote(file) + " -m qpsk -f 1/2"
                               " --preambles " + v.first + " --headless 2> " + quote(elog));
            const size_t total = readFloats(file).size();
            // Frames from the epoch on, and the preamble every transmission starts with.
            bool fits = false;
            for (size_t nf = 1; nf < 10000 && !fits; ++nf) {
                const size_t np = v.second == AirPreambles::None
                                      ? 1 : static_cast<size_t>(carrierPreamblesIn(c, 0, nf));
                fits = np * carrierPreambleSamples(c) + nf * carrierFrameSamples(c) + tail == total;
            }
            const int rd = run(quote(dec) + " -i " + quote(file) + " -o " + quote(out) +
                               " -m qpsk -f 1/2 2> " + quote(dlog));
            CHECK(re == 0 && fits && rd == 0 && !contains(slurp(dlog), "Warning"),
                  (std::string("--preambles ") + v.first +
                   ": the file has that layout and gw_decode reads all of it").c_str());
        }
        const int rd = run(quote(dec) + " -i " + quote(file) + " -o " + quote(out) +
                           " --preambles none 2> " + quote(dlog));
        CHECK(rd == 1 && contains(slurp(dlog), "transmitter's setting"),
              "gw_decode takes no --preambles");
        std::remove(file.c_str());
    }

    // ---------------------------------------------------------------- pinned preamble
    std::printf("\n=== A pinned preamble through cli::makeCliStreamConfig ===\n");
    {
        const CarrierLinkConfig plain = toolConfig(kQpskHalf);
        const OFDMParams& ofdm = plain.ofdm;
        FrameParams pin;
        pin.profile_long_syms = static_cast<uint8_t>(plain.air.preamble_long_syms + 1);
        const CarrierLinkConfig pinned = cli::makeCliStreamConfig(ofdm, kQpskHalf, true, {}, pin);
        CHECK(pinned.air.preamble_long_syms == pin.profile_long_syms &&
              pinned.air.frame.symbols == plain.air.frame.symbols,
              "a pinned preamble is the carrier's, the frame length stays the plan's");
        FrameParams low;
        low.profile_long_syms = 1;
        std::string said;
        try {
            (void)cli::makeCliStreamConfig(ofdm, kQpskHalf, true, {}, low);
        } catch (const std::invalid_argument& e) {
            said = e.what();
        }
        CHECK(contains(said, "Frame profile long_syms is 1, below the ") &&
              contains(said, "Set it to 0 for automatic."),
              "a count below the need is refused with the sentence");
    }

    // ---------------------------------------------------------------- 6
    std::printf("\n=== 6. declared modes and a pinned preamble through the tools ===\n");
    {
        // The frame follows from the plan, so a file made with another set of
        // declared modes decodes, as long as both sets give the same preamble.
        const OFDMParams o = toolConfig(kQpskHalf).ofdm;
        const int bpsk12 = linkModeFor(Modulation::BPSK, FECRate::Rate_1_2);
        const int bpsk14 = linkModeFor(Modulation::BPSK, FECRate::Rate_1_4);
        const unsigned k = toolConfig(kQpskHalf).air.preamble_long_syms;
        const unsigned k_low = cli::makeCliStreamConfig(o, kQpskHalf, true,
                                   {static_cast<uint8_t>(bpsk14)}).air.preamble_long_syms;
        CHECK(cli::makeCliStreamConfig(o, kQpskHalf, true, {static_cast<uint8_t>(bpsk12)})
                  .air.preamble_long_syms == k && k_low > k,
              "on the default plan BPSK 1/2 leaves the preamble alone and BPSK 1/4 lengthens it");
        const std::string wav3 = pre + "_tone3.wav";
        const std::string raw3 = pre + "_declared.raw";
        const std::string out3 = pre + "_declared.wav";
        const std::string plan = pre + "_plan.json";
        CHECK(writeToneWav(wav3, 60), "wrote a 60-frame tone WAV");
        const auto encodes = [&](const std::string& flags) {
            std::remove(raw3.c_str());
            const int rc = run(quote(enc) + " -i " + quote(wav3) + " -o " + quote(raw3) +
                               " -m qpsk -f 1/2" + flags + " --headless 2> " + quote(elog));
            if (rc != 0) std::printf("    encoder said: %s", slurp(elog).c_str());
            return rc == 0;
        };
        const auto decodes = [&](const std::string& flags, const char* mode_flags = " -m qpsk -f 1/2") {
            std::remove(out3.c_str());
            const int rc = run(quote(dec) + " -i " + quote(raw3) + " -o " + quote(out3) +
                               mode_flags + flags + " 2> " + quote(dlog));
            std::vector<float> pcm;
            wav::WavInfo info{};
            std::string err;
            return rc == 0 && wav::readFloat(out3, pcm, info, &err) && pcm.size() == 60 * kFrameSamps;
        };
        CHECK(encodes(" --declare bpsk:1/2") && decodes("") && decodes(" --declare qam16:1/2"),
              "a file made with another set of declared modes decodes");
        CHECK(encodes("") && decodes("", " -m qam16 -f 3/4"),
              "the decoder reads the mode from the signal: -m qam16 -f 3/4 decodes a QPSK 1/2 file");
        CHECK(encodes(" --declare bpsk:1/4") && decodes(" --declare bpsk:1/4") && decodes(""),
              "a declared mode that lengthens the preamble: the decoder tunes in from the pilots without knowing of it");
        CHECK(!decodes(" --no-pilot-search"), "at preambles alone it must be declared at both ends");
        CHECK(contains(slurp(dlog), "preamble length"), "and the refusal names the preamble's length");

        const unsigned pin_k = k_low + 1;
        const std::string flags = " --long-syms " + std::to_string(pin_k);
        CHECK(encodes(flags) && decodes(flags), "a pinned preamble at both ends decodes");
        CHECK(decodes(""), "without the pin the decoder tunes in from the pilots");
        CHECK(!decodes(" --no-pilot-search"), "and at preambles alone it gets nothing");

        // The same pin from a configuration file.
        AppState st;
        st.ofdm.modulation = Modulation::QPSK;
        st.frame.fec_rate = FECRate::Rate_1_2;
        st.frame.profile_long_syms = static_cast<uint8_t>(pin_k);
        {
            std::ofstream f(plan, std::ios::binary);
            f << serializeConfig(st);
        }
        CHECK(encodes(" --plan " + quote(plan)) && decodes(flags),
              "a carrier built from --plan carries the pin the option carries");
        CHECK(decodes(" --plan " + quote(plan)), "gw_decode with --plan decodes it too");
        // A flag on the line wins over the file.
        CHECK(!decodes(" --no-pilot-search --plan " + quote(plan) + " --long-syms " + std::to_string(pin_k + 1)),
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
        CHECK(r4 != 0 && contains(slurp(elog), "--frame-symbols is no longer a setting"),
              "--frame-symbols is refused, saying the length is fixed");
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
        const std::string wavN = pre + "_num.wav";
        const std::string rawN = pre + "_num.raw";
        const std::string outN = pre + "_num_out.wav";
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

    std::remove(wav2.c_str());
    std::remove(good.c_str());
    }

    for (const auto& f : {wav, raw, out, elog, dlog}) std::remove(f.c_str());
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
