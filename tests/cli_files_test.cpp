/**
 * @file cli_files_test.cpp
 * @brief What gw_encode, gw_decode, and the file readers do with files: names
 *        outside ASCII, stereo, cut-off and self-overwriting input, files
 *        over 2 GB, and the service descriptor.
 *
 * The large files are sparse: their size is real to the file system and takes
 * no space, and the readers have to seek past it. The files with unusual names
 * are made and looked for through std::filesystem::u8path, which is the wide
 * API on Windows, so the check does not lean on this program's code page.
 *
 * Usage (from ctest): cli_files_test <gw_encode> <gw_decode> <gw_modem> <work dir>
 * Exits non-zero if any assertion fails.
 */
#include "iq_io.hpp"
#include "../cli/cli_link.hpp"
#include "../cli/wav_io.hpp"
#include "../include/iq_converter.hpp"
#include "../include/opus_codec.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <winioctl.h>
#include <io.h>
#endif

using namespace gw;
namespace fs = std::filesystem;

namespace {

int g_failed = 0, g_checks = 0;
std::string g_last_log;

void check(bool ok, const std::string& what) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    std::printf("  FAIL: %s\n", what.c_str());
    if (!g_last_log.empty()) std::printf("    last tool output: %s\n", g_last_log.c_str());
}

std::string slurp(const fs::path& p) {
    std::ifstream f(p, std::ios::binary);
    std::ostringstream s;
    s << f.rdbuf();
    return s.str();
}

std::string quote(const std::string& s) { return "\"" + s + "\""; }

/** Run a command line given as UTF-8; its output goes to g_last_log. */
int run(const std::string& cmd) {
    const std::string line = cmd + " > run.log 2>&1";
#ifdef _WIN32
    const std::wstring wide = fs::u8path("\"" + line + "\"").wstring();
    const int rc = _wsystem(wide.c_str());
#else
    int rc = std::system(line.c_str());
    rc = (rc & 0xFF) ? -1 : (rc >> 8);
#endif
    g_last_log = slurp("run.log");
    return rc;
}

bool said(const std::string& what) { return g_last_log.find(what) != std::string::npos; }

/** A second of audio, one tone per channel. */
std::vector<float> tones(const std::vector<float>& hz, size_t frames) {
    std::vector<float> pcm(frames * hz.size());
    for (size_t i = 0; i < frames; ++i)
        for (size_t c = 0; c < hz.size(); ++c)
            pcm[i * hz.size() + c] = 0.4f * std::sin(6.2831853f * hz[c] * float(i) / 48000.f);
    return pcm;
}

/** Power of one frequency in one channel, after the codec's start. */
double powerAt(const std::vector<float>& pcm, size_t channels, size_t c, double hz) {
    double re = 0, im = 0;
    const size_t frames = pcm.size() / channels;
    for (size_t i = 4800; i < frames && i < 40000; ++i) {
        const double a = 6.283185307179586 * hz * double(i) / 48000.0;
        re += pcm[i * channels + c] * std::cos(a);
        im += pcm[i * channels + c] * std::sin(a);
    }
    return re * re + im * im;
}

void putU32(std::string& s, uint32_t v) {
    for (int i = 0; i < 4; ++i) s += char((v >> (8 * i)) & 0xFF);
}
void putU16(std::string& s, uint16_t v) {
    s += char(v & 0xFF);
    s += char(v >> 8);
}

/** A WAV whose `data` chunk stands behind a chunk of `gap` bytes that is never
 *  written, so the file system keeps it sparse. False when this file system
 *  cannot. `pcm_bytes` follow as the data. */
bool writeSparseWav(const std::string& path, uint16_t tag, uint16_t bits, uint32_t gap,
                    const std::string& pcm_bytes) {
    std::string head = "RIFF";
    putU32(head, uint32_t(4 + 24 + 8 + gap + 8 + pcm_bytes.size()));
    head += "WAVEfmt ";
    putU32(head, 16);
    putU16(head, tag);
    putU16(head, 2);
    putU32(head, 48000);
    putU32(head, 48000u * 2u * (bits / 8u));
    putU16(head, uint16_t(2 * (bits / 8)));
    putU16(head, bits);
    head += "JUNK";
    putU32(head, gap);
    std::string tail = "data";
    putU32(tail, uint32_t(pcm_bytes.size()));
    tail += pcm_bytes;

    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
#ifdef _WIN32
    DWORD got = 0;
    const HANDLE h = reinterpret_cast<HANDLE>(_get_osfhandle(_fileno(f)));
    bool ok = DeviceIoControl(h, FSCTL_SET_SPARSE, nullptr, 0, nullptr, 0, &got, nullptr) != 0;
#else
    bool ok = true;
#endif
    ok = ok && std::fwrite(head.data(), 1, head.size(), f) == head.size();
    ok = ok && wav::detail::seek64(f, uint64_t(head.size()) + gap);
    ok = ok && std::fwrite(tail.data(), 1, tail.size(), f) == tail.size();
    return std::fclose(f) == 0 && ok;
}

void testNames(const std::string& enc, const std::string& dec) {
    std::printf("\n=== names outside ASCII ===\n");
    // "Jos\u00e9 \u0420\u0430\u0434\u0438\u043e" and Japanese names: no single
    // Windows code page holds both.
    const std::string dir = "Jos\xC3\xA9 \xD0\xA0\xD0\xB0\xD0\xB4\xD0\xB8\xD0\xBE";
    const std::string in = dir + "/\xE6\x97\xA5\xE6\x9C\xAC.wav";
    const std::string raw = dir + "/\xE9\x9F\xB3.raw";
    const std::string out = dir + "/\xE5\x87\xBA.wav";
    const std::string plan = dir + "/\xE8\xA8\x88.json";
    fs::remove_all(fs::u8path(dir));
    fs::create_directories(fs::u8path(dir));

    const std::vector<float> pcm = tones({800.f}, 48000);
    check(wav::writeFloat16("names_in.wav", pcm.data(), pcm.size(), 48000, 1),
          "the input is written");
    fs::rename("names_in.wav", fs::u8path(in));
    {
        std::ofstream f(fs::u8path(plan), std::ios::binary);
        f << serializeConfig(AppState{});
    }

    check(run(quote(enc) + " -i " + quote(in) + " -o " + quote(raw) + " --plan " + quote(plan)) == 0,
          "gw_encode reads, writes, and takes a plan by these names");
    check(fs::exists(fs::u8path(raw)), "the .raw stands under its own name");
    check(said(raw), "the name comes through a pipe unchanged");
    check(run(quote(dec) + " -i " + quote(raw) + " -o " + quote(out) + " --plan " + quote(plan)) == 0,
          "gw_decode reads and writes by these names");
    check(fs::exists(fs::u8path(out)) && fs::file_size(fs::u8path(out)) > 90000,
          "the WAV stands under its own name");
    check(said(out), "and is named unchanged");
    check(run(quote(enc) + " -i " + quote(dir + "/\xC5\x81.wav") + " -o names.raw") == 2 &&
              said(dir + "/\xC5\x81.wav"),
          "a missing input is named as it was typed");
    fs::remove_all(fs::u8path(dir));
}

void testStereo(const std::string& enc, const std::string& dec) {
    std::printf("\n=== stereo and mono ===\n");
    const std::vector<float> two = tones({600.f, 1500.f}, 48000);
    check(wav::writeFloat16("st.wav", two.data(), two.size(), 48000, 2), "stereo input");
    check(run(quote(enc) + " -i st.wav -o st.raw -m qam64") == 0 && !said("as mono"),
          "a stereo WAV encodes in stereo where the mode has the room");
    check(run(quote(dec) + " -i st.raw -o st_out.wav -m qam64") == 0, "it decodes");
    check(said("2 channels, stereo"), "gw_decode says it wrote two channels");
    std::vector<float> out;
    wav::WavInfo info;
    std::string err;
    const bool read = wav::readFloat("st_out.wav", out, info, &err);
    check(read && info.channels == 2, "the WAV has two channels " + err);
    if (read && info.channels == 2) {
        check(powerAt(out, 2, 0, 600) > 10 * powerAt(out, 2, 0, 1500), "left holds the left tone");
        check(powerAt(out, 2, 1, 1500) > 10 * powerAt(out, 2, 1, 600), "right holds the right tone");
        check(info.num_frames >= 48000 && info.num_frames < 52000, "it is one second long");
    }

    const std::vector<float> one = tones({600.f}, 48000);
    check(wav::writeFloat16("mo.wav", one.data(), one.size(), 48000, 1), "mono input");
    check(run(quote(enc) + " -i mo.wav -o mo.raw") == 0 && run(quote(dec) + " -i mo.raw -o mo_out.wav") == 0 &&
              said("1 channel, mono"),
          "a mono stream decodes to one channel and says so");
    check(wav::readFloat("mo_out.wav", out, info, &err) && info.channels == 1, "a mono WAV");

    // The default mode carries less than Opus wants for two channels.
    check(run(quote(enc) + " -i st.wav -o low.raw") == 0 && said("as mono") && said("faster mode"),
          "a bitrate too low for stereo is warned about");
    check(run(quote(dec) + " -i low.raw -o low_out.wav") == 0 && said("1 channel, mono") &&
              wav::readFloat("low_out.wav", out, info, &err) && info.channels == 1,
          "and that stream decodes to mono, as the warning said");
}

void testInput(const std::string& enc, const std::string& dec, const std::string& modem) {
    std::printf("\n=== cut-off input, input as output, help ===\n");
    const std::vector<float> pcm = tones({800.f}, 48000);
    check(wav::writeFloat16("cut.wav", pcm.data(), pcm.size(), 48000, 1), "input");
    check(run(quote(enc) + " -i cut.wav -o cut.raw") == 0 && !said("cut off"),
          "a whole WAV is not called cut off");
    fs::resize_file("cut.wav", 44 + 2 * 24978);
    check(run(quote(enc) + " -i cut.wav -o cut.raw --headless") == 0 &&
              said("holds 24978 of the 48000 sample frames"),
          "a cut WAV is encoded with a warning that says how much is there");

    const std::string before = slurp("cut.wav");
    std::vector<std::string> spellings = {"cut.wav", "./cut.wav",
                                          fs::absolute("cut.wav").u8string()};
#ifdef _WIN32
    spellings.push_back("CUT.WAV");
    spellings.push_back(".\\cut.wav");
#endif
    for (const std::string& o : spellings) {
        check(run(quote(enc) + " -i cut.wav -o " + quote(o)) == 1 && said("is the input file"),
              "-o " + o + " is refused");
        check(slurp("cut.wav") == before, "and the input is as it was");
    }

    const std::string raw = slurp("cut.raw");
    check(run(quote(dec) + " -i cut.raw -o ./cut.raw") == 1 && said("is the input file") &&
              slurp("cut.raw") == raw,
          "gw_decode refuses to write over its input too");

    for (const std::string& tool : {enc, dec, modem}) {
        run(quote(tool) + " --help");
        check(said("Exit status"), "--help lists the exit codes: " + tool);
    }
}

void testLargeFiles() {
    std::printf("\n=== files over 2 GB ===\n");
    g_last_log.clear();
    constexpr uint32_t kGap = 2300000000u;
    std::string ints, floats;
    for (int i = 0; i < 200; ++i) putU16(ints, uint16_t(i));
    for (int i = 0; i < 200; ++i) {
        const float v = float(i) / 256.f;
        uint32_t u;
        std::memcpy(&u, &v, 4);
        putU32(floats, u);
    }
    std::vector<float> out;
    wav::WavInfo info;
    std::string err;

    if (!writeSparseWav("big.wav", 1, 16, kGap, ints)) {
        std::printf("  SKIPPED: this file system does not make sparse files\n");
    } else {
        check(wav::readFloat("big.wav", out, info, &err) && out.size() == 200 &&
                  info.num_frames == 100 && out[199] == 199.f / 32768.f,
              "a WAV over 2 GB is read: " + err);
    }
    if (writeSparseWav("big_iq.wav", 3, 32, kGap, floats)) {
        IQPlayer player;
        const bool ok = player.open("big_iq.wav", &err);
        check(ok && player.total() == 100, "an I/Q recording over 2 GB opens: " + err);
        ComplexSample s[100];
        check(ok && player.read(s, 100) == 100 && s[99] == ComplexSample(198.f / 256.f, 199.f / 256.f),
              "with its samples");
    }
    fs::remove("big.wav");
    fs::remove("big_iq.wav");

    if (writeSparseWav("huge.wav", 1, 16, 0xFFFFFF00u, ints)) {
        check(!wav::readFloat("huge.wav", out, info, &err) &&
                  err.find("larger than 4 GB") != std::string::npos,
              "a file over 4 GB is refused as such: " + err);
    }
    fs::remove("huge.wav");

    const float one = 0.f;
    check(!wav::writeFloat16("never.wav", &one, size_t(0x80000000u), 48000, 1, &err) &&
              err.find("too long for a WAV file") != std::string::npos && !fs::exists("never.wav"),
          "audio past the format's 4 GB is not written: " + err);

    IQPlayer player;
    check(!player.open("mo.wav", &err) && err.find("not an I/Q recording") != std::string::npos,
          "a mono WAV is refused as no I/Q recording: " + err);
    check(!player.open("no_such.wav", &err) && err.find("cannot open") != std::string::npos,
          "a missing file is called that: " + err);
}

void testPlanMode(const std::string& enc) {
    std::printf("\n=== the mode of a plan file ===\n");
    const std::vector<float> pcm = tones({800.f}, 48000);
    check(wav::writeFloat16("plan_in.wav", pcm.data(), pcm.size(), 48000, 1), "the input is written");
    const auto plan = [](const char* path, Modulation m, FECRate f) {
        AppState st;
        st.ofdm.modulation = m;
        st.frame.fec_rate = f;
        std::ofstream o(path, std::ios::binary);
        o << serializeConfig(st);
    };
    plan("plan_mode.json", Modulation::QAM16, FECRate::Rate_3_4);
    plan("plan_bad.json", Modulation::QPSK, FECRate::Rate_2_5);
    const std::string base = quote(enc) + " -i plan_in.wav -o plan.raw --plan ";
    check(run(base + "plan_mode.json") == 0 && g_last_log.find("16-QAM 3/4") != std::string::npos,
          "the file's mode is sent: " + g_last_log);
    check(run(base + "plan_mode.json -m qpsk -f 1/2") == 0 && g_last_log.find("QPSK 1/2") != std::string::npos,
          "a mode on the command line wins: " + g_last_log);
    check(run(base + "plan_bad.json") != 0 && g_last_log.find("not a mode") != std::string::npos,
          "a file whose pair is no mode is refused: " + g_last_log);
}

/** A file as gw_decode reads it, holding what gw_encode never writes: a station
 *  that sends streams 2 and 4, no stream 0, and announces a stream 1 that never
 *  comes. */
bool writeStation(const std::string& path) {
    OFDMParams ofdm;
    ofdm.fft_size = 256;
    ofdm.modulation = Modulation::QPSK;
    ofdm.sample_rate = 48000;
    ofdm.target_bw_hz = autoSignalBandwidthHz(48000, 12000.f);
    const int mode = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    if (mode < 0) return false;
    const CarrierLinkConfig cfg = cli::makeCliStreamConfig(ofdm, mode, true);
    CarrierTx tx(cfg);
    ServiceDescriptor d;
    d.station = "Three Streams";
    for (const uint8_t id : {uint8_t{1}, uint8_t{2}, uint8_t{4}}) {
        ServiceStream st;
        st.id = id;
        st.name = id == 1 ? "Never" : id == 2 ? "Second" : "Fourth";
        d.streams.push_back(st);
    }
    if (!tx.setDescriptor(d)) return false;
    OpusConfig oc;
    oc.sample_rate = 48000;
    oc.channels = 1;
    oc.frame_ms = 20.f;
    oc.bitrate = 12000;
    OpusAudioEncoder two(oc), four(oc);
    IQUpconverter up(48000, 12000.f);
    std::ofstream out(path, std::ios::binary);
    const auto write = [&out](const std::vector<float>& x) {
        out.write(reinterpret_cast<const char*>(x.data()), static_cast<std::streamsize>(x.size() * sizeof(float)));
    };
    const auto frame = [&]() {
        ComplexBuf bb;
        tx.emitFrame(bb);
        std::vector<float> x;
        up.upconvert(bb, x);
        write(x);
    };
    const std::vector<float> a = tones({700.f}, 960), b = tones({1900.f}, 960);
    std::vector<uint8_t> packet;
    for (int i = 0; i < 150; ++i) {
        if (!two.encode(a.data(), packet) || !tx.push(2, packet.data(), packet.size())) return false;
        if (!four.encode(b.data(), packet) || !tx.push(4, packet.data(), packet.size())) return false;
        while (tx.queuedBytes() >= tx.framePayloadBytes()) frame();
    }
    while (tx.queuedBytes() > 0 || tx.framesUntilSent() > 0) frame();
    write(std::vector<float>(cli::cliTailSamples(cfg), 0.f));
    return out.good();
}

/** Names through the tools, --stream, and a station without a stream 0. */
void testService(const std::string& enc, const std::string& dec, const std::string& modem) {
    std::printf("\n=== the service descriptor ===\n");
    const std::vector<float> pcm = tones({800.f}, 96000);
    check(wav::writeFloat16("sv.wav", pcm.data(), pcm.size(), 48000, 1), "input");
    check(run(quote(enc) + " -i sv.wav -o sv.raw -m qam16 --station Harbor --stream-name News") == 0,
          "names are accepted");
    check(run(quote(dec) + " -i sv.raw -o sv_out.wav -m qam16") == 0, "and the file decodes");
    check(said("Station: Harbor") && said("Stream 0, News: ") && said("mono, 20 ms") && said("(decoded)"),
          "the station and its stream are printed");
    check(run(quote(enc) + " -i sv.wav -o sv.raw --station \"A name that is longer than the thirty-one bytes a name has\"")
              == 0 && said("Warning: --station is sent as"),
          "a long name is cut and said so");
    check(run(quote(enc) + " -i sv.wav -o sv.raw") == 0, "without names");
    check(run(quote(dec) + " -i sv.raw -o sv_out.wav") == 0 && !said("Station:") && said("Stream 0: "),
          "the stream is still described");
    check(run(quote(dec) + " -i sv.raw -o sv_out.wav --stream 7") == 1, "--stream 7 is refused");
    run(quote(dec) + " -i sv.raw -o sv_out.wav --stream 3");
    check(said("packets on streams other than 3"), "--stream picks the stream decoded");

    check(writeStation("st0.raw"), "a file without stream 0 is written");
    const auto heard = [&](const std::string& extra, double hz, double other, const char* mark) {
        std::remove("st0.wav");
        check(run(quote(dec) + " -i st0.raw -o st0.wav" + extra) == 0, "it decodes" + extra);
        check(said("Station: Three Streams") && said("Stream 1, Never: ") && said(mark), "and is printed" + extra);
        std::vector<float> out;
        wav::WavInfo info;
        std::string err;
        const bool read = wav::readFloat("st0.wav", out, info, &err) && info.channels == 1;
        check(read && powerAt(out, 1, 0, hz) > 100.0 * powerAt(out, 1, 0, other),
              "the right stream is in the WAV" + extra);
    };
    heard("", 700.0, 1900.0, "Stream 2, Second: music, mono, 20 ms (decoded)");
    heard(" --stream 4", 1900.0, 700.0, "Stream 4, Fourth: music, mono, 20 ms (decoded)");

    check(run(quote(modem) + " --mode internal -d 4 -m qam16 --station Harbor --stream-name News") == 0 &&
              said("Station: Harbor") && said("Stream 0, News: ") && said("(decoded)"),
          "gw_modem sends and prints the names");
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 5) {
        std::fprintf(stderr, "usage: cli_files_test <gw_encode> <gw_decode> <gw_modem> <work dir>\n");
        return 2;
    }
    // The tool paths are build outputs; the work files go in a folder of their own.
    const std::string enc = argv[1], dec = argv[2], modem = argv[3];
    const fs::path work = fs::u8path(argv[4]) / "cli_files";
    fs::create_directories(work);
    fs::current_path(work);

    testNames(enc, dec);
    testStereo(enc, dec);
    testInput(enc, dec, modem);
    testLargeFiles();
    testPlanMode(enc);
    testService(enc, dec, modem);

    std::printf("\ncli_files_test: %d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
