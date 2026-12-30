/**
 * @file frontend_test.cpp
 * @brief Analog-front-end regressions: IQ WAV loader, carrier placement with
 *        rate adaptation, and the AGC's block/step contract.
 *
 * Each section pins a front-end defect that shipped because nothing
 * measured it (the resampler amplitude/SDR and decimator stopband checks
 * that belong to the same set live in dsp_primitives_test):
 *
 *   1. IQPlayer (include/iq_io.hpp) against hostile and unusual headers.
 *      A standards-conformant float WAV with an 18-byte fmt chunk and a
 *      'fact' chunk used to load header bytes as I/Q (first sample
 *      (9.18e-39, 2.63e+20), 101 samples for 100); a 44-byte file declaring
 *      a 4 GiB payload used to attempt the 4 GiB allocation.
 *   2. SoundcardModem with enable_resampler on and the OFDM rate half the
 *      audio rate: a baseband tone must leave the modem at exactly
 *      center_freq + tone, and come back at the tone frequency with unity
 *      amplitude. Mixers built at the OFDM rate but run at the audio rate put
 *      the carrier at center_freq x ofdm_rate / audio_rate instead — only a
 *      modem talking to itself could not tell.
 *   3. AGC: the gain is constant across each update block, blocks stay
 *      contiguous across process() calls of arbitrary size, the step between
 *      blocks never exceeds max_step_db once the loop has seeded, a locked
 *      AGC does not move at all, and a loop locked before it ever set a gain
 *      (the squelch-shut state a receiver starts in) still seeds its gain
 *      from the first block after the lock is released — also end to end
 *      through SoundcardModem with the squelch on.
 *
 * Run with:  ./frontend_test
 * Exits non-zero if any assertion fails.
 */

#include "types.hpp"
#include "iq_io.hpp"
#include "iq_converter.hpp"
#include "soundcard_modem.hpp"
#include "carrier_link.hpp"
#include "link_modes.hpp"

#include <algorithm>
#include <random>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace gw;

namespace {

int g_passed = 0;
int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) { ++g_passed; std::printf("  [PASS] %s\n", msg); }            \
        else      { ++g_failed; std::printf("  [FAIL] %s\n", msg); }            \
    } while (0)

// ---------------------------------------------------------------------------
// 1. IQPlayer
// ---------------------------------------------------------------------------

std::string scratchPath(const char* name) {
    const char* tdir = std::getenv("TMPDIR");
    if (!tdir) tdir = std::getenv("TEMP");
    if (!tdir) tdir = std::getenv("TMP");
    return (tdir ? std::string(tdir) : std::string(".")) + "/" + name;
}

struct Scratch {
    std::string path;
    explicit Scratch(std::string p) : path(std::move(p)) {}
    ~Scratch() { std::remove(path.c_str()); }
    Scratch(const Scratch&) = delete;
    Scratch& operator=(const Scratch&) = delete;
};

void put16(std::vector<uint8_t>& v, uint16_t x) {
    v.push_back(static_cast<uint8_t>(x & 0xFF));
    v.push_back(static_cast<uint8_t>(x >> 8));
}
void put32(std::vector<uint8_t>& v, uint32_t x) {
    for (int i = 0; i < 4; ++i) v.push_back(static_cast<uint8_t>((x >> (8 * i)) & 0xFF));
}
void putTag(std::vector<uint8_t>& v, const char* t) {
    v.insert(v.end(), t, t + 4);
}
void putFloat(std::vector<uint8_t>& v, float f) {
    uint32_t u;
    std::memcpy(&u, &f, sizeof(u));
    put32(v, u);
}

// fmt chunk for 2-channel float32 at 48 kHz. fmt_len 16 / 18 / 40; 40 means
// WAVE_FORMAT_EXTENSIBLE with the IEEE-float SubFormat GUID.
void putFmt(std::vector<uint8_t>& v, uint32_t fmt_len, uint16_t code = 3,
            uint16_t bits = 32) {
    putTag(v, "fmt ");
    put32(v, fmt_len);
    put16(v, fmt_len == 40 ? 0xFFFE : code);
    put16(v, 2);                          // channels
    put32(v, 48000);                      // sample rate
    put32(v, 48000u * 2u * (bits / 8u));  // byte rate
    put16(v, static_cast<uint16_t>(2 * (bits / 8)));
    put16(v, bits);
    if (fmt_len >= 18) put16(v, static_cast<uint16_t>(fmt_len == 40 ? 22 : 0));
    if (fmt_len == 40) {
        put16(v, bits);                   // valid bits
        put32(v, 0x3);                    // channel mask
        put16(v, code);                   // SubFormat GUID, first two bytes
        const uint8_t tail[14] = {0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x80,
                                  0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71};
        v.insert(v.end(), tail, tail + 14);
    }
}

// Finalize a RIFF: patch the RIFF size and write the file.
bool writeRiff(std::vector<uint8_t> v, const std::string& path) {
    const uint32_t riff = static_cast<uint32_t>(v.size() - 8);
    for (int i = 0; i < 4; ++i) v[4 + i] = static_cast<uint8_t>((riff >> (8 * i)) & 0xFF);
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const size_t w = std::fwrite(v.data(), 1, v.size(), f);
    return std::fclose(f) == 0 && w == v.size();
}

std::vector<uint8_t> riffHeader() {
    std::vector<uint8_t> v;
    putTag(v, "RIFF");
    put32(v, 0);          // patched by writeRiff
    putTag(v, "WAVE");
    return v;
}

// n known samples (i, -i/2) as the data chunk, with a declared size that may lie.
void putData(std::vector<uint8_t>& v, size_t n, uint32_t declared_bytes) {
    putTag(v, "data");
    put32(v, declared_bytes);
    for (size_t i = 0; i < n; ++i) {
        putFloat(v, 0.001f * static_cast<float>(i + 1));
        putFloat(v, -0.0005f * static_cast<float>(i + 1));
    }
}

bool samplesAreRamp(IQPlayer& pl, size_t n) {
    std::vector<ComplexSample> got(n + 4);
    const size_t k = pl.read(got.data(), got.size());
    if (k != n) return false;
    for (size_t i = 0; i < n; ++i) {
        if (got[i] != ComplexSample(0.001f * static_cast<float>(i + 1),
                                    -0.0005f * static_cast<float>(i + 1)))
            return false;
    }
    return true;
}

void testIQPlayer() {
    std::printf("\n=== 1. IQPlayer header handling ===\n");
    const Scratch s(scratchPath("gw_frontend_iq.wav"));

    {   // 18-byte fmt (cbSize = 0) and a 'fact' chunk ahead of the data.
        auto v = riffHeader();
        putFmt(v, 18);
        putTag(v, "fact"); put32(v, 4); put32(v, 100);
        putData(v, 100, 100 * 8);
        IQPlayer pl;
        const bool ok = writeRiff(v, s.path) && pl.open(s.path);
        CHECK(ok && pl.total() == 100 && samplesAreRamp(pl, 100),
              "18-byte fmt + fact chunk: 100 samples, first is (0.001, -0.0005)");
    }
    {   // WAVE_FORMAT_EXTENSIBLE, 40-byte fmt, float SubFormat.
        auto v = riffHeader();
        putFmt(v, 40);
        putData(v, 64, 64 * 8);
        IQPlayer pl;
        const bool ok = writeRiff(v, s.path) && pl.open(s.path);
        CHECK(ok && pl.total() == 64 && samplesAreRamp(pl, 64),
              "WAVE_FORMAT_EXTENSIBLE float: codec taken from the SubFormat");
    }
    {   // An odd-sized chunk before 'data' is followed by a pad byte.
        auto v = riffHeader();
        putFmt(v, 16);
        putTag(v, "LIST"); put32(v, 3);
        v.push_back('a'); v.push_back('b'); v.push_back('c'); v.push_back(0);
        putData(v, 10, 10 * 8);
        IQPlayer pl;
        const bool ok = writeRiff(v, s.path) && pl.open(s.path);
        CHECK(ok && pl.total() == 10 && samplesAreRamp(pl, 10),
              "odd-sized chunk + pad byte ahead of data is skipped correctly");
    }
    {   // 44-byte file declaring a 4 GiB payload that is not there.
        auto v = riffHeader();
        putFmt(v, 16);
        putData(v, 0, 0xFFFFFFFFu);
        IQPlayer pl;
        const bool ok = writeRiff(v, s.path) && pl.open(s.path);
        CHECK(v.size() == 44 && !ok,
              "44-byte header declaring 0xFFFFFFFF payload bytes: refused");
    }
    {   // Over-declared payload with 16 real samples: clamp, do not over-read.
        auto v = riffHeader();
        putFmt(v, 16);
        putData(v, 16, 0xFFFFFFF0u);
        IQPlayer pl;
        const bool ok = writeRiff(v, s.path) && pl.open(s.path);
        CHECK(ok && pl.total() == 16 && samplesAreRamp(pl, 16),
              "over-declared data chunk clamped to the 16 samples on disk");
    }
    {   // Not float32 stereo: must be refused, not reinterpreted.
        auto v = riffHeader();
        putFmt(v, 16, 1, 16);
        putData(v, 8, 8 * 8);
        IQPlayer pl;
        const bool ok = writeRiff(v, s.path) && pl.open(s.path);
        CHECK(!ok, "16-bit PCM IQ file refused (only float32 stereo is read)");
    }
    {   // No data chunk at all.
        auto v = riffHeader();
        putFmt(v, 16);
        IQPlayer pl;
        const bool ok = writeRiff(v, s.path) && pl.open(s.path);
        CHECK(!ok, "fmt chunk with no data chunk refused");
    }
    {   // Recorder -> player round trip.
        IQRecorder rec;
        std::vector<ComplexSample> x(500);
        for (size_t i = 0; i < x.size(); ++i)
            x[i] = ComplexSample(0.001f * static_cast<float>(i + 1),
                                 -0.0005f * static_cast<float>(i + 1));
        bool ok = rec.open(s.path, 48000);
        if (ok) { rec.write(x.data(), x.size()); rec.close(); }
        ok = ok && !rec.writeFailed();
        IQPlayer pl;
        ok = ok && pl.open(s.path);
        CHECK(ok && pl.total() == 500 && pl.sampleRate() == 48000 &&
              samplesAreRamp(pl, 500),
              "IQRecorder -> IQPlayer round trip: 500 samples exact at 48 kHz");
    }
}

// ---------------------------------------------------------------------------
// 2. Carrier placement with the resampler on
// ---------------------------------------------------------------------------

// Amplitude of a real tone at `f` Hz (whole number of cycles analyzed) and
// the fraction of the buffer's power it accounts for.
double realToneAmp(const std::vector<float>& x, size_t from, size_t n,
                   double f, double fs, double* power_fraction) {
    double re = 0.0, im = 0.0, tot = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double ph = 2.0 * M_PI * f * static_cast<double>(i) / fs;
        const double v  = x[from + i];
        re += v * std::cos(ph);
        im -= v * std::sin(ph);
        tot += v * v;
    }
    const double amp = 2.0 * std::sqrt(re * re + im * im) / static_cast<double>(n);
    if (power_fraction)
        *power_fraction = (tot > 0.0) ? (0.5 * amp * amp * static_cast<double>(n)) / tot : 0.0;
    return amp;
}

// Complex tone amplitude at `f` Hz and the fraction of power it accounts for.
double complexToneAmp(const ComplexBuf& x, size_t from, size_t n, double f,
                      double fs, double* power_fraction) {
    std::complex<double> acc(0.0, 0.0);
    double tot = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double ph = -2.0 * M_PI * f * static_cast<double>(i) / fs;
        const std::complex<double> v(x[from + i].real(), x[from + i].imag());
        acc += v * std::complex<double>(std::cos(ph), std::sin(ph));
        tot += std::norm(v);
    }
    const double amp = std::abs(acc) / static_cast<double>(n);
    if (power_fraction)
        *power_fraction = (tot > 0.0) ? amp * amp * static_cast<double>(n) / tot : 0.0;
    return amp;
}

void testResamplerCarrierPlacement() {
    std::printf("\n=== 2. Carrier placement with the resampler on ===\n");
    const uint32_t audio_rate = 48000, ofdm_rate = 24000;
    const double fc = 12000.0, tone = 500.0;

    OFDMParams p;
    p.fft_size     = 256;
    p.sample_rate  = ofdm_rate;
    p.target_bw_hz = 6000.f;
    ModemConfig mc;
    mc.sample_rate      = audio_rate;
    mc.ofdm_sample_rate = ofdm_rate;
    mc.enable_resampler = true;
    mc.center_freq      = static_cast<float>(fc);
    mc.signal_bw        = 6000.f;
    mc.loopback         = true;
    // A linear chain for the amplitude check: AGC pinned at 0 dB.
    mc.agc.initial_gain = 0.f;
    mc.agc.max_gain     = 0.f;
    mc.agc.min_gain     = 0.f;

    SoundcardModem modem(mc, p);
    char msg[220];
    std::snprintf(msg, sizeof(msg),
                  "rates: tx %u / rx %u / ofdm %u Hz", modem.txRate(),
                  modem.rxRate(), modem.ofdmRate());
    CHECK(modem.txRate() == audio_rate && modem.rxRate() == audio_rate &&
          modem.ofdmRate() == ofdm_rate, msg);

    // 0.5 s of a unit complex tone at +500 Hz, at the OFDM rate.
    const size_t n_in = ofdm_rate / 2;
    ComplexBuf bb(n_in);
    for (size_t i = 0; i < n_in; ++i) {
        const double ph = 2.0 * M_PI * tone * static_cast<double>(i) /
                          static_cast<double>(ofdm_rate);
        bb[i] = ComplexSample(static_cast<float>(std::cos(ph)),
                              static_cast<float>(std::sin(ph)));
    }
    modem.transmit(bb);

    std::vector<float> pb(modem.loopbackRingAvailable());
    pb.resize(modem.receiveRaw(pb.data(), pb.size()));
    // Analyze the steady-state middle: 0.25 s, a whole number of cycles of
    // both candidate frequencies at 48 kHz (every frequency here is a
    // multiple of 4 Hz).
    const size_t from = pb.size() / 4, n = audio_rate / 4;
    double frac_right = 0.0, frac_wrong = 0.0;
    const double a_right = (pb.size() >= from + n)
        ? realToneAmp(pb, from, n, fc + tone, audio_rate, &frac_right) : 0.0;
    const double wrong_f = fc * ofdm_rate / audio_rate + tone * ofdm_rate / audio_rate;
    const double a_wrong = (pb.size() >= from + n)
        ? realToneAmp(pb, from, n, wrong_f, audio_rate, &frac_wrong) : 0.0;
    std::snprintf(msg, sizeof(msg),
                  "passband tone at fc + 500 = %.0f Hz carries %.4f of the "
                  "power (amp %.4f); %.0f Hz (mixer at the wrong rate) %.1f dB below",
                  fc + tone, frac_right, a_right, wrong_f,
                  20.0 * std::log10(std::max(a_right, 1e-30) /
                                    std::max(a_wrong, 1e-30)));
    CHECK(frac_right > 0.99 && a_wrong < 1e-3 * a_right, msg);

    // And back: receive() downconverts at 48 kHz and resamples to 24 kHz.
    modem.transmitRaw(pb.data(), pb.size());
    ComplexBuf rx;
    for (;;) {
        ComplexBuf r = modem.receive(9600);
        if (r.empty()) break;
        rx.insert(rx.end(), r.begin(), r.end());
    }
    const size_t rfrom = rx.size() / 4, rn = ofdm_rate / 4;
    double rfrac = 0.0;
    const double ramp = (rx.size() >= rfrom + rn)
        ? complexToneAmp(rx, rfrom, rn, tone, ofdm_rate, &rfrac) : 0.0;
    std::snprintf(msg, sizeof(msg),
                  "round trip: %zu -> %zu samples, tone back at +500 Hz with "
                  "amplitude %.4f (%.2f dB) carrying %.5f of the power",
                  n_in, rx.size(), ramp, 20.0 * std::log10(std::max(ramp, 1e-30)),
                  rfrac);
    CHECK(std::fabs(20.0 * std::log10(std::max(ramp, 1e-30))) < 0.5 &&
          rfrac > 0.999, msg);
}

// ---------------------------------------------------------------------------
// 3. AGC block / step contract
// ---------------------------------------------------------------------------

void testAgcBlocks() {
    std::printf("\n=== 3. AGC gain is per-block and step-limited ===\n");
    AGCConfig cfg;
    cfg.block_size  = 288;     // one FFT-256 / CP-1/8 symbol at 48 kHz
    cfg.max_step_db = 0.5f;
    AGC agc(48000, cfg);

    // A positive constant input makes the applied gain readable sample by
    // sample: out / in. Levels step -40 dB -> 0 dB -> -60 dB so the loop has
    // to move a long way in both directions: the last step needs 60 dB of
    // gain change, 120 blocks at 0.5 dB per block, so each level gets 200.
    const size_t B = cfg.block_size;
    const size_t blocks_per_level = 200;
    const float levels[] = { 0.01f, 1.0f, 0.001f };
    std::vector<float> in;
    for (float lv : levels) in.insert(in.end(), blocks_per_level * B, lv);
    std::vector<float> out = in;

    // Feed in awkward buffer sizes so blocks straddle process() calls.
    const size_t sizes[] = { 97, 1000, 1, 288, 4095, 13 };
    size_t pos = 0, k = 0;
    while (pos < out.size()) {
        const size_t n = std::min(sizes[k++ % 6], out.size() - pos);
        agc.process(out.data() + pos, n);
        pos += n;
    }

    const size_t n_blocks = out.size() / B;
    size_t non_constant = 0, big_steps = 0;
    double worst_step = 0.0;
    std::vector<double> g_db(n_blocks, 0.0);
    for (size_t b = 0; b < n_blocks; ++b) {
        const double g0 = static_cast<double>(out[b * B]) / static_cast<double>(in[b * B]);
        for (size_t i = 1; i < B; ++i) {
            const double g = static_cast<double>(out[b * B + i]) /
                             static_cast<double>(in[b * B + i]);
            if (std::fabs(g - g0) > 1e-6 * g0) { ++non_constant; break; }
        }
        g_db[b] = 20.0 * std::log10(g0);
    }
    // Block 0 runs at the initial gain and block 1 at the seeded one (the
    // first non-silent block seeds the loop outright); every later change is
    // a controlled step.
    for (size_t b = 2; b < n_blocks; ++b) {
        const double step = std::fabs(g_db[b] - g_db[b - 1]);
        worst_step = std::max(worst_step, step);
        if (step > static_cast<double>(cfg.max_step_db) + 1e-3) ++big_steps;
    }
    char msg[200];
    std::snprintf(msg, sizeof(msg),
                  "gain constant inside every %zu-sample block across ragged "
                  "process() calls (%zu of %zu blocks not)", B, non_constant,
                  n_blocks);
    CHECK(non_constant == 0, msg);
    std::snprintf(msg, sizeof(msg),
                  "block-to-block step <= %.1f dB after seeding (worst %.3f dB, "
                  "%zu over)", static_cast<double>(cfg.max_step_db), worst_step,
                  big_steps);
    CHECK(big_steps == 0 && worst_step > 0.4, msg);

    // It must actually get there: at the end of each level the output is at
    // the target (within 1 dB) — a step limiter that never moves passes the
    // two checks above.
    size_t off_target = 0;
    double lvl_db[3] = {0.0, 0.0, 0.0};
    for (size_t l = 0; l < 3; ++l) {
        const size_t last = (l + 1) * blocks_per_level * B - 1;
        lvl_db[l] = 20.0 * std::log10(static_cast<double>(out[last]) /
                                      static_cast<double>(cfg.target_rms));
        if (std::fabs(lvl_db[l]) > 1.0) ++off_target;
    }
    std::snprintf(msg, sizeof(msg),
                  "output reaches the %.2f target within 1 dB at the end of each "
                  "of the 3 levels (%+.2f / %+.2f / %+.2f dB)",
                  static_cast<double>(cfg.target_rms), lvl_db[0], lvl_db[1],
                  lvl_db[2]);
    CHECK(off_target == 0, msg);

    // Locked: nothing moves, whatever the input does.
    AGC locked(48000, cfg);
    std::vector<float> warm(20 * B, 0.1f);
    locked.process(warm.data(), warm.size());
    const float g_lock = locked.gainDB();
    locked.lock(true);
    // Input 1.0, so each output sample IS the applied linear gain.
    std::vector<float> jo(40 * B, 1.0f);
    locked.process(jo.data(), jo.size());
    double worst_dev = 0.0;
    for (float g : jo)
        worst_dev = std::max(worst_dev,
                             std::fabs(20.0 * std::log10(static_cast<double>(g)) -
                                       static_cast<double>(g_lock)));
    std::snprintf(msg, sizeof(msg),
                  "locked AGC holds %.2f dB through a +20 dB input step "
                  "(worst deviation %.2e dB, gainDB after %.2f)",
                  static_cast<double>(g_lock), worst_dev,
                  static_cast<double>(locked.gainDB()));
    CHECK(worst_dev < 1e-3 &&
          std::fabs(static_cast<double>(locked.gainDB() - g_lock)) < 1e-6, msg);

    // Locked BEFORE the loop has ever set a gain (the squelch-shut state a
    // receiver starts in), on an idle floor and on digital silence: when the
    // lock is released the first non-silent block must still seed the gain
    // outright. The loop used to count the locked measurements as its seed
    // and then slew from the initial 0 dB at 0.5 dB per block — 28 blocks
    // for the 14 dB this signal needs, while the preamble goes by.
    const float idle_levels[] = { 0.0005f, 0.f };
    for (float idle : idle_levels) {
        AGC pre(48000, cfg);
        pre.lock(true);
        std::vector<float> floor_in(30 * B, idle);
        pre.process(floor_in.data(), floor_in.size());
        const double g_held = static_cast<double>(pre.gainDB());
        pre.lock(false);
        // 0.05 in -> 0.25 target: 20log10(5) = 13.98 dB of gain wanted.
        std::vector<float> sig(10 * B, 0.05f);
        pre.process(sig.data(), sig.size());
        // Block 0 after the release runs at the held gain; block 1 onward at
        // the seeded one.
        const double out_db = 20.0 * std::log10(
            static_cast<double>(sig[2 * B]) / static_cast<double>(cfg.target_rms));
        std::snprintf(msg, sizeof(msg),
                      "locked from reset on %s: gain held at %.2f dB, then the "
                      "first unlocked block seeds it (output %+.2f dB from "
                      "target two blocks after release)",
                      idle > 0.f ? "an idle floor" : "digital silence",
                      g_held, out_db);
        CHECK(std::fabs(g_held - static_cast<double>(cfg.initial_gain)) < 1e-6 &&
              std::fabs(out_db) < 0.5, msg);
    }
}

// The same case end to end: SoundcardModem locks its AGC while the squelch
// is shut, and the squelch starts shut. Silence, then a carrier 40 dB below
// full scale: once the gate opens the AGC must reach its operating gain
// within a few blocks, not walk there over the next half second.
void testAgcSquelchOpen() {
    std::printf("\n=== 3b. AGC seeds when the squelch first opens ===\n");
    OFDMParams p;
    p.fft_size     = 256;
    p.sample_rate  = 48000;
    p.target_bw_hz = 19200.f;
    ModemConfig mc;
    mc.sample_rate       = 48000;
    mc.center_freq       = 12000.f;
    mc.signal_bw         = 19200.f;
    mc.loopback          = true;
    mc.enable_rx_squelch = true;
    SoundcardModem modem(mc, p);

    // 0.2 s of digital silence, then 0.6 s of a 12.5 kHz carrier at 0.01
    // peak (-43 dBFS RMS, above the default -50 dBFS open threshold).
    const size_t fs = 48000;
    std::vector<float> pb(fs / 5, 0.f);
    const size_t tone_len = fs * 6 / 10;
    for (size_t i = 0; i < tone_len; ++i)
        pb.push_back(0.01f * static_cast<float>(
            std::sin(2.0 * M_PI * 12500.0 * static_cast<double>(i) / 48000.0)));
    modem.transmitRaw(pb.data(), pb.size());

    // Receive in 10 ms pieces and read the AGC gain after each.
    std::vector<float> gain_db;
    for (;;) {
        ComplexBuf r = modem.receive(480);
        if (r.empty()) break;
        gain_db.push_back(modem.agcGainDB());
    }
    const size_t pieces_silence = (fs / 5) / 480;           // 20
    const size_t at_100ms = pieces_silence + 10;            // 0.1 s into the carrier
    char msg[240];
    if (gain_db.size() < at_100ms + 20) {
        std::snprintf(msg, sizeof(msg), "received %zu pieces, expected about %zu",
                      gain_db.size(), (pb.size()) / 480);
        CHECK(false, msg);
        return;
    }
    const double held  = static_cast<double>(gain_db[pieces_silence - 1]);
    const double early = static_cast<double>(gain_db[at_100ms]);
    const double final_g = static_cast<double>(gain_db.back());
    std::snprintf(msg, sizeof(msg),
                  "gain %.2f dB through the silence (squelch shut), %.2f dB 0.1 s "
                  "after the carrier starts, %.2f dB at the end: within 1 dB of "
                  "its operating gain by 0.1 s",
                  held, early, final_g);
    CHECK(std::fabs(held - static_cast<double>(mc.agc.initial_gain)) < 1e-6 &&
          final_g > 20.0 && std::fabs(early - final_g) < 1.0, msg);
}

} // namespace

// planConverterFilters: the automatic TX/RX converter lowpass design and its
// override semantics, checked against the contract in soundcard_modem.hpp
// over FFT 64..1024 x 2.4..19.2 kHz at 48 kHz, fc 12 kHz:
//   - passband flat to the design ripple up to the occupied edge;
//   - RX image rejection at least kMinImageRejectionDb (mean over the image);
//   - automatic lengths within kMaxAutoTaps, over_budget exactly when the
//     combined span exceeds the budget, TX span not shorter than RX;
//   - lpf_taps / tx_lpf_taps: 1 = no filter, N = forced to N (cut to
//     kMaxForcedTaps), 0 = automatic; complex loopback has no plan.
void testConverterFilterPlan() {
    std::printf("\n[converter filter plan]\n");
    int bad = 0, cases = 0;
    char first[240] = {0};
    for (uint16_t fft : {uint16_t(64), uint16_t(128), uint16_t(256), uint16_t(1024)})
    for (float bw : {2400.f, 4800.f, 9600.f, 19200.f}) {
        OFDMParams p;
        p.fft_size = fft;
        p.sample_rate = 48000;
        p.target_bw_hz = bw;
        ModemConfig mc;
        mc.sample_rate = 48000;
        mc.center_freq = 12000.f;
        mc.signal_bw   = bw;
        const ConverterFilterPlan plan = planConverterFilters(mc, p);
        ++cases;
        const bool ok =
            plan.active && plan.txTaps() > 1 && plan.rxTaps() > 1 &&
            plan.txTaps() <= converter_filter::kMaxAutoTaps &&
            plan.rxTaps() <= converter_filter::kMaxAutoTaps &&
            plan.txTaps() >= plan.rxTaps() &&
            std::fabs(plan.rx.passband_dev_db) <= 0.1f &&
            std::fabs(plan.tx.passband_dev_db) <= 0.1f &&
            plan.rx_image_rejection_db <= -converter_filter::kMinImageRejectionDb &&
            plan.over_budget == (plan.combined_spread > plan.spread_budget) &&
            !plan.image_overlaps_band;
        if (!ok) {
            ++bad;
            if (first[0] == '\0')
                std::snprintf(first, sizeof(first),
                    " first failure FFT %u / %.0f: taps %zu/%zu, ripple %.3f/%.3f dB, "
                    "image %.1f dB, span %.1f of %.1f, over=%d",
                    fft, static_cast<double>(bw), plan.txTaps(), plan.rxTaps(),
                    static_cast<double>(plan.tx.passband_dev_db),
                    static_cast<double>(plan.rx.passband_dev_db),
                    static_cast<double>(plan.rx_image_rejection_db),
                    static_cast<double>(plan.combined_spread),
                    static_cast<double>(plan.spread_budget), plan.over_budget ? 1 : 0);
        }
    }
    char msg[400];
    std::snprintf(msg, sizeof(msg),
                  "automatic plan over %d configurations: flat passband, "
                  ">= %.0f dB image rejection, lengths <= %zu, over_budget "
                  "consistent (%d bad)%s", cases,
                  static_cast<double>(converter_filter::kMinImageRejectionDb),
                  converter_filter::kMaxAutoTaps, bad, first);
    CHECK(bad == 0, msg);

    // Override semantics on one configuration.
    OFDMParams p;
    p.fft_size = 256;
    p.sample_rate = 48000;
    p.target_bw_hz = 9600.f;
    ModemConfig mc;
    mc.sample_rate = 48000;
    mc.center_freq = 12000.f;
    mc.signal_bw   = 9600.f;
    mc.lpf_taps = 1;  mc.tx_lpf_taps = 1;
    const ConverterFilterPlan none = planConverterFilters(mc, p);
    mc.lpf_taps = 65; mc.tx_lpf_taps = 33;
    const ConverterFilterPlan forced = planConverterFilters(mc, p);
    mc.lpf_taps = 5000; mc.tx_lpf_taps = 0;
    const ConverterFilterPlan capped = planConverterFilters(mc, p);
    ModemConfig cx = mc;
    cx.complex_loopback = true;
    const ConverterFilterPlan cplx = planConverterFilters(cx, p);
    std::snprintf(msg, sizeof(msg),
                  "overrides: 1 -> no filter (%zu/%zu taps), forced 33/65 -> "
                  "%zu/%zu, 5000 -> %zu (cap %zu), TX 0 -> automatic %zu, "
                  "complex loopback -> no plan (%d)",
                  none.txTaps(), none.rxTaps(), forced.txTaps(), forced.rxTaps(),
                  capped.rxTaps(), converter_filter::kMaxForcedTaps,
                  capped.txTaps(), cplx.active ? 1 : 0);
    CHECK(none.txTaps() == 0 && none.rxTaps() == 0 &&
          forced.txTaps() == 33 && forced.rxTaps() == 65 &&
          forced.tx.forced_length && forced.rx.forced_length &&
          capped.rxTaps() == converter_filter::kMaxForcedTaps &&
          capped.txTaps() > 1 && !capped.tx.forced_length &&
          !cplx.active, msg);
}

// ---------------------------------------------------------------------------
// 6. LoopbackChannel impairments: FM composite, frequency shift, rising noise
// ---------------------------------------------------------------------------

// Run `in` through `ch` in irregular blocks; the output is concatenated.
std::vector<float> runChannel(LoopbackChannel& ch, const std::vector<float>& in) {
    static const size_t blocks[] = {4800, 997, 1, 480, 3333, 12000};
    std::vector<float> out, tmp;
    size_t pos = 0, b = 0;
    while (pos < in.size()) {
        const size_t n = std::min(blocks[b++ % 6], in.size() - pos);
        ch.process(in.data() + pos, n, tmp);
        out.insert(out.end(), tmp.begin(), tmp.end());
        pos += n;
    }
    return out;
}

// Amplitude of the component at `f` Hz (single-bin DFT over x[from, to)).
double toneAmp(const std::vector<float>& x, size_t from, size_t to,
               double f, double fs) {
    const double w = 2.0 * 3.14159265358979323846 * f / fs;
    double re = 0.0, im = 0.0;
    for (size_t i = from; i < to; ++i) {
        re += x[i] * std::cos(w * static_cast<double>(i));
        im -= x[i] * std::sin(w * static_cast<double>(i));
    }
    return 2.0 * std::sqrt(re * re + im * im) / static_cast<double>(to - from);
}

// Welch power spectrum: Hann window, 50 % overlap, radix-2 FFT of size n.
// Returns the one-sided density in power per Hz (a unit sine of amplitude A
// has total power A^2 / 2).
std::vector<double> welchPsd(const std::vector<float>& x, size_t from,
                             size_t n, double fs) {
    const double pi = 3.14159265358979323846;
    std::vector<double> win(n), psd(n / 2 + 1, 0.0);
    double wpow = 0.0;
    for (size_t i = 0; i < n; ++i) {
        win[i] = 0.5 - 0.5 * std::cos(2.0 * pi * static_cast<double>(i) / static_cast<double>(n));
        wpow += win[i] * win[i];
    }
    size_t segs = 0;
    std::vector<std::complex<double>> a(n);
    for (size_t s = from; s + n <= x.size(); s += n / 2) {
        for (size_t i = 0; i < n; ++i) a[i] = x[s + i] * win[i];
        for (size_t i = 1, j = 0; i < n; ++i) {            // bit reversal
            size_t bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap(a[i], a[j]);
        }
        for (size_t len = 2; len <= n; len <<= 1) {
            const std::complex<double> wl = std::polar(1.0, -2.0 * pi / static_cast<double>(len));
            for (size_t i = 0; i < n; i += len) {
                std::complex<double> w(1.0, 0.0);
                for (size_t k = 0; k < len / 2; ++k) {
                    const std::complex<double> u = a[i + k], v = a[i + k + len / 2] * w;
                    a[i + k] = u + v; a[i + k + len / 2] = u - v; w *= wl;
                }
            }
        }
        for (size_t k = 0; k <= n / 2; ++k) psd[k] += std::norm(a[k]);
        ++segs;
    }
    for (size_t k = 0; k <= n / 2; ++k) {
        psd[k] *= (k == 0 || k == n / 2 ? 1.0 : 2.0) / (fs * wpow * static_cast<double>(segs));
    }
    return psd;
}

double bandPower(const std::vector<double>& psd, size_t n, double fs,
                 double lo, double hi) {
    const double df = fs / static_cast<double>(n);
    double p = 0.0;
    for (size_t k = 0; k < psd.size(); ++k) {
        const double f = static_cast<double>(k) * df;
        if (f >= lo && f < hi) p += psd[k] * df;
    }
    return p;
}

bool channelThrows(const LoopbackChannelConfig& c) {
    try { LoopbackChannel ch(c); } catch (const std::invalid_argument&) { return true; }
    return false;
}

void testChannelImpairments() {
    std::printf("\n=== 6. LoopbackChannel: composite, frequency shift, rising noise ===\n");
    char msg[256];
    const double fs = 192000.0;
    const double pi = 3.14159265358979323846;

    // 6a. Off = identical. Delay, ppm and noise as in the engine tests; the
    // only difference is that the sample rate is set and the new fields are
    // written out at their zero values. imp_ must not be built.
    {
        std::vector<float> in(48000);
        for (size_t i = 0; i < in.size(); ++i)
            in[i] = static_cast<float>(0.5 * std::sin(2.0 * pi * 12000.0 * static_cast<double>(i) / 48000.0));
        LoopbackChannelConfig a; a.clock_ppm = 30.0; a.delay_samples = 0.5; a.snr_db = 30.0;
        LoopbackChannelConfig b = a;
        b.sample_rate_hz = 48000.0;
        b.composite = FmCompositeConfig{};
        b.freq_shift_hz = 0.0; b.fm_noise_density = 0.0; b.fm_noise_ref_hz = 0.0;
        LoopbackChannel ca(a), cb(b);
        const std::vector<float> oa = runChannel(ca, in), ob = runChannel(cb, in);
        const bool same = oa.size() == ob.size() &&
                          std::memcmp(oa.data(), ob.data(), oa.size() * sizeof(float)) == 0;
        CHECK(same && LoopbackChannelConfig{}.active() == false,
              "6a all three new impairments off: output bit-identical, config inactive");
        // Only the new fields differ between a and b, and b.sample_rate_hz
        // alone does not make a configuration active.
        LoopbackChannelConfig only_rate; only_rate.sample_rate_hz = 48000.0;
        CHECK(!only_rate.active(), "6a a sample rate alone is not an impairment");
    }

    // 6b. Composite levels and where they sit.
    {
        const size_t N = 192000;
        const std::vector<float> zeros(N, 0.f);
        const size_t skip = 4000;   // filter start-up
        {   // pilot alone
            LoopbackChannelConfig c; c.sample_rate_hz = fs; c.composite.pilot_level = 0.1;
            LoopbackChannel ch(c);
            const std::vector<float> o = runChannel(ch, zeros);
            const double a = toneAmp(o, skip, o.size(), 19000.0, fs);
            std::snprintf(msg, sizeof msg, "6b pilot alone: 19 kHz amplitude %.5f for 0.1 set", a);
            CHECK(std::fabs(a - 0.1) < 0.001, msg);
        }
        {   // all four on, pilot measured among the others
            LoopbackChannelConfig c; c.sample_rate_hz = fs;
            c.composite.mono_level = 0.2; c.composite.pilot_level = 0.09;
            c.composite.stereo_level = 0.2; c.composite.rds_level = 0.05;
            LoopbackChannel ch(c);
            const std::vector<float> o = runChannel(ch, zeros);
            const double a = toneAmp(o, skip, o.size(), 19000.0, fs);
            std::snprintf(msg, sizeof msg,
                          "6b pilot with mono, stereo and rds on: %.5f for 0.09 set", a);
            CHECK(std::fabs(a - 0.09) < 0.0045, msg);

            const size_t n = 1 << 14;
            const std::vector<double> psd = welchPsd(o, skip, n, fs);
            const double tot = bandPower(psd, n, fs, 0.0, fs / 2.0);
            const double in_bands = bandPower(psd, n, fs, 0.0, 17000.0) +
                                    bandPower(psd, n, fs, 18900.0, 19100.0) +
                                    bandPower(psd, n, fs, 22000.0, 54000.0) +
                                    bandPower(psd, n, fs, 54500.0, 59400.0);
            std::snprintf(msg, sizeof msg,
                          "6b composite power within 0-17, 19, 22-54 and 54.5-59.4 kHz: %.4f of total",
                          in_bands / tot);
            CHECK(in_bands / tot > 0.99, msg);
            const double above = bandPower(psd, n, fs, 60000.0, fs / 2.0);
            std::snprintf(msg, sizeof msg, "6b power above 60 kHz: %.2e of total", above / tot);
            CHECK(above / tot < 1e-3, msg);
        }
        {   // each noise component alone: RMS and band
            LoopbackChannelConfig c; c.sample_rate_hz = fs; c.composite.mono_level = 0.1;
            LoopbackChannel ch(c);
            const std::vector<float> o = runChannel(ch, zeros);
            double e = 0.0;
            for (size_t i = skip; i < o.size(); ++i) e += o[i] * o[i];
            const double rms = std::sqrt(e / static_cast<double>(o.size() - skip));
            const size_t n = 1 << 14;
            const std::vector<double> psd = welchPsd(o, skip, n, fs);
            const double tot = bandPower(psd, n, fs, 0.0, fs / 2.0);
            const double lo = bandPower(psd, n, fs, 0.0, 50.0) / tot;
            const double hi = bandPower(psd, n, fs, 19000.0, fs / 2.0) / tot;
            std::snprintf(msg, sizeof msg, "6b mono alone: RMS %.4f for 0.1 set", rms);
            CHECK(std::fabs(rms - 0.1) < 0.006, msg);
            std::snprintf(msg, sizeof msg,
                          "6b mono alone: %.2e of power below 50 Hz, %.2e above 19 kHz", lo, hi);
            CHECK(lo < 0.01 && hi < 1e-3, msg);
        }
        {
            LoopbackChannelConfig c; c.sample_rate_hz = fs; c.composite.stereo_level = 0.1;
            LoopbackChannel ch(c);
            const std::vector<float> o = runChannel(ch, zeros);
            double e = 0.0;
            for (size_t i = skip; i < o.size(); ++i) e += o[i] * o[i];
            const double rms = std::sqrt(e / static_cast<double>(o.size() - skip));
            const size_t n = 1 << 14;
            const std::vector<double> psd = welchPsd(o, skip, n, fs);
            const double tot = bandPower(psd, n, fs, 0.0, fs / 2.0);
            const double in = bandPower(psd, n, fs, 22000.0, 54000.0) / tot;
            std::snprintf(msg, sizeof msg,
                          "6b stereo alone: RMS %.4f (0.1 / sqrt 2 = 0.0707 expected), %.4f of power in 22-54 kHz",
                          rms, in);
            CHECK(std::fabs(rms - 0.1 / std::sqrt(2.0)) < 0.005 && in > 0.99, msg);
        }
        {
            LoopbackChannelConfig c; c.sample_rate_hz = fs; c.composite.rds_level = 0.1;
            LoopbackChannel ch(c);
            const std::vector<float> o = runChannel(ch, zeros);
            float pk = 0.f;
            for (float v : o) pk = std::max(pk, std::fabs(v));
            const size_t n = 1 << 14;
            const std::vector<double> psd = welchPsd(o, skip, n, fs);
            const double tot = bandPower(psd, n, fs, 0.0, fs / 2.0);
            const double in = bandPower(psd, n, fs, 57000.0 - 2400.0, 57000.0 + 2400.0) / tot;
            std::snprintf(msg, sizeof msg,
                          "6b rds alone: peak %.4f for 0.1 set, %.4f of power within 57 kHz +- 2.4 kHz",
                          static_cast<double>(pk), in);
            CHECK(pk <= 0.1001f && pk > 0.095f && in > 0.9, msg);
        }
        {   // continuity across block sizes: same output for any block split
            LoopbackChannelConfig c; c.sample_rate_hz = fs;
            c.composite.mono_level = 0.1; c.composite.pilot_level = 0.1;
            c.composite.stereo_level = 0.1; c.composite.rds_level = 0.1;
            c.freq_shift_hz = 500.0; c.fm_noise_density = 1e-4; c.fm_noise_ref_hz = 10000.0;
            std::vector<float> in(20000);
            for (size_t i = 0; i < in.size(); ++i) in[i] = static_cast<float>(0.3 * std::sin(0.3 * static_cast<double>(i)));
            LoopbackChannel c1(c), c2(c);
            const std::vector<float> o1 = runChannel(c1, in);   // irregular blocks
            std::vector<float> o2, tmp;
            c2.process(in.data(), in.size(), tmp);              // one block
            o2 = tmp;
            double md = 0.0;
            for (size_t i = 0; i < std::min(o1.size(), o2.size()); ++i)
                md = std::max(md, static_cast<double>(std::fabs(o1[i] - o2[i])));
            std::snprintf(msg, sizeof msg,
                          "6b all impairments on: one block or irregular blocks, same sizes and max difference %.2e",
                          md);
            CHECK(o1.size() == o2.size() && md < 1e-5, msg);
        }
    }

    // 6c. Frequency shift.
    {
        const size_t N = 192000;
        const size_t skip = 2000;
        const double tones[] = {3000.0, 12000.0, 40000.0, 80000.0};
        const double shifts[] = {1700.0, -1700.0, 20000.0};
        double worst_rej = 1e9, worst_err = 0.0, worst_gain = 0.0;
        for (double f : tones) for (double d : shifts) {
            std::vector<float> in(N);
            for (size_t i = 0; i < N; ++i)
                in[i] = static_cast<float>(0.5 * std::sin(2.0 * pi * f * static_cast<double>(i) / fs));
            LoopbackChannelConfig c; c.sample_rate_hz = fs; c.freq_shift_hz = d;
            LoopbackChannel ch(c);
            const std::vector<float> o = runChannel(ch, in);
            const double want_f = f + d, img_f = std::fabs(f - d);
            // Skip cases where the shifted tone or its image leaves the band.
            if (want_f >= 90000.0 || want_f <= 1000.0 || img_f >= 90000.0) continue;
            const double a_main = toneAmp(o, skip, o.size(), want_f, fs);
            const double a_img  = toneAmp(o, skip, o.size(), img_f, fs);
            const double a_old  = toneAmp(o, skip, o.size(), f, fs);
            const double rej = 20.0 * std::log10(a_main / std::max(std::max(a_img, a_old), 1e-12));
            worst_rej = std::min(worst_rej, rej);
            worst_err = std::max(worst_err, std::fabs(a_main - 0.5) / 0.5);
            worst_gain = std::max(worst_gain, std::fabs(a_main / 0.5 - 1.0));
            std::printf("    tone %6.0f Hz shift %+6.0f Hz: amplitude %.5f (0.5 in), image rejection %.1f dB\n",
                        f, d, a_main, rej);
        }
        std::snprintf(msg, sizeof msg,
                      "6c shift: every tone lands at f + shift, amplitude error at most %.4f", worst_err);
        CHECK(worst_err < 0.01, msg);
        std::snprintf(msg, sizeof msg,
                      "6c shift: worst image rejection %.1f dB over tones 3 to 80 kHz", worst_rej);
        CHECK(worst_rej > 70.0, msg);
    }

    // 6c2. Frequency ramp on top of the shift: phase continuous, the shift at
    // time t is shift + ramp * t. A 12 kHz tone, shift 1700 Hz, ramp 300 Hz/s,
    // 1 s at 192 kHz: the output, turned back by the ideal phase (the tone's
    // 127-sample delay, then the shift's integral), has a mean of 0.25 (half the
    // 0.5 amplitude); turned back by the phase of a fixed shift it averages out.
    {
        const size_t N = 192000;
        const double f = 12000.0, shift = 1700.0, ramp = 300.0;
        std::vector<float> in(N);
        for (size_t i = 0; i < N; ++i)
            in[i] = static_cast<float>(0.5 * std::sin(2.0 * pi * f * static_cast<double>(i) / fs));
        LoopbackChannelConfig c; c.sample_rate_hz = fs; c.freq_shift_hz = shift; c.freq_shift_ramp_hz_per_s = ramp;
        LoopbackChannel ch(c);
        const std::vector<float> o = runChannel(ch, in);
        auto meanMag = [&](double r) {
            double re = 0.0, im = 0.0; size_t cnt = 0;
            for (size_t n = 2000; n < o.size(); ++n, ++cnt) {
                const double t = static_cast<double>(n) / fs;
                const double ph = 2.0 * pi * (f * (static_cast<double>(n) - 127.0) / fs + shift * t + 0.5 * r * t * t);
                re += o[n] * std::cos(ph); im -= o[n] * std::sin(ph);
            }
            return std::sqrt(re * re + im * im) / static_cast<double>(cnt);
        };
        const double with_ramp = meanMag(ramp), without = meanMag(0.0);
        std::snprintf(msg, sizeof msg,
                      "6c2 ramp: mean after the ideal phase %.4f (0.25 expected), after a fixed shift's phase %.4f",
                      with_ramp, without);
        CHECK(std::fabs(with_ramp - 0.25) < 0.005 && without < 0.02, msg);
        // The output's frequency at the end: shift + ramp * 1 s above the tone, from a block of the last 0.1 s.
        const double f_end = f + shift + ramp * 0.95;   // mid-point of the last 0.1 s
        double best_f = 0.0, best_a = 0.0;
        for (double g = f_end - 40.0; g <= f_end + 40.0; g += 2.0) {
            const double a = toneAmp(o, o.size() - 19200, o.size(), g, fs);
            if (a > best_a) { best_a = a; best_f = g; }
        }
        std::snprintf(msg, sizeof msg, "6c2 ramp: in the last 0.1 s the strongest component is at %.0f Hz (%.0f expected at its middle)", best_f, f_end);
        CHECK(std::fabs(best_f - f_end) <= 16.0, msg);   // the 0.1 s block's bin width is 10 Hz and the ramp sweeps 30 Hz across it
        // Block split independence with a ramp.
        {
            LoopbackChannel c2(c);
            std::vector<float> one;
            c2.process(in.data(), in.size(), one);
            double md = 0.0;
            for (size_t i = 0; i < std::min(o.size(), one.size()); ++i)
                md = std::max(md, static_cast<double>(std::fabs(o[i] - one[i])));
            std::snprintf(msg, sizeof msg, "6c2 ramp: one block or irregular blocks, same sizes and max difference %.2e", md);
            CHECK(o.size() == one.size() && md < 1e-5, msg);
        }
        // A ramp that carries the shift to half the rate is refused while running.
        {
            LoopbackChannelConfig r2; r2.sample_rate_hz = fs; r2.freq_shift_ramp_hz_per_s = 1.0e6;
            LoopbackChannel ch2(r2);
            bool threw = false;
            try { runChannel(ch2, in); } catch (const std::runtime_error&) { threw = true; }
            CHECK(threw, "6c2 ramp: a shift that reaches half the sample rate throws");
        }
    }

    // 6d. Noise rising with frequency.
    {
        const size_t N = 192000 * 10;
        const double dens = 2.0e-4, fref = 10000.0;
        const std::vector<float> zeros(N, 0.f);
        LoopbackChannelConfig c; c.sample_rate_hz = fs; c.fm_noise_density = dens;
        c.fm_noise_ref_hz = fref;
        LoopbackChannel ch(c);
        const std::vector<float> o = runChannel(ch, zeros);
        const size_t n = 1 << 13;
        const std::vector<double> psd = welchPsd(o, 2000, n, fs);
        const double df = fs / static_cast<double>(n);
        // Third-octave bands from 5 to 80 kHz: measured mean density against
        // the model dens^2 (f / fref)^2 averaged over the same bins.
        double worst_dev = 0.0;
        std::vector<double> lf, ldb;
        for (double lo = 5000.0; lo * 1.2599 <= 80500.0; lo *= 1.2599) {
            const double hi = lo * 1.2599;
            double m = 0.0, mod = 0.0; size_t cnt = 0;
            for (size_t k = 0; k < psd.size(); ++k) {
                const double f = static_cast<double>(k) * df;
                if (f >= lo && f < hi) {
                    m += psd[k]; mod += dens * dens * (f / fref) * (f / fref); ++cnt;
                }
            }
            const double dev = 10.0 * std::log10(m / mod);
            worst_dev = std::max(worst_dev, std::fabs(dev));
            lf.push_back(std::log2(std::sqrt(lo * hi)));
            ldb.push_back(10.0 * std::log10(m / static_cast<double>(cnt)));
            std::printf("    %6.0f-%6.0f Hz: measured %+.2f dB against the model\n", lo, hi, dev);
        }
        double sx = 0, sy = 0, sxx = 0, sxy = 0; const double m = static_cast<double>(lf.size());
        for (size_t i = 0; i < lf.size(); ++i) { sx += lf[i]; sy += ldb[i]; sxx += lf[i]*lf[i]; sxy += lf[i]*ldb[i]; }
        const double slope = (m * sxy - sx * sy) / (m * sxx - sx * sx);
        std::snprintf(msg, sizeof msg,
                      "6d rising noise: slope %.3f dB per octave over 5-80 kHz at 192 kHz (6.02 ideal)", slope);
        CHECK(std::fabs(slope - 6.0206) < 1.0, msg);
        std::snprintf(msg, sizeof msg,
                      "6d rising noise: every third-octave band within %.2f dB of the model, level set at 10 kHz", worst_dev);
        CHECK(worst_dev < 1.0, msg);
    }

    // 6e. Refusals.
    {
        auto base = [] { LoopbackChannelConfig c; c.sample_rate_hz = 192000.0; return c; };
        LoopbackChannelConfig c;
        c = base(); c.composite.rds_level = 0.1; c.sample_rate_hz = 96000.0;
        CHECK(channelThrows(c), "6e rds at 96 kHz (59.4 kHz above half rate) refused");
        c = base(); c.composite.rds_level = 0.1; c.sample_rate_hz = 48000.0;
        CHECK(channelThrows(c), "6e rds at 48 kHz refused");
        c = base(); c.composite.stereo_level = 0.1; c.sample_rate_hz = 96000.0;
        CHECK(channelThrows(c), "6e stereo (53 kHz) at 96 kHz refused");
        c = base(); c.composite.pilot_level = 0.1; c.sample_rate_hz = 32000.0;
        CHECK(channelThrows(c), "6e pilot at 32 kHz refused");
        c = base(); c.composite.mono_level = 0.1; c.sample_rate_hz = 24000.0;
        CHECK(channelThrows(c), "6e mono (15 kHz) at 24 kHz refused");
        c = base(); c.composite.rds_level = 0.1;
        CHECK(!channelThrows(c), "6e rds at 192 kHz accepted");
        c = base(); c.composite.pilot_level = 0.1; c.sample_rate_hz = 48000.0;
        CHECK(!channelThrows(c), "6e pilot alone at 48 kHz accepted");
        c = base(); c.composite.pilot_level = -0.1;
        CHECK(channelThrows(c), "6e negative level refused");
        c = base(); c.composite.pilot_level = 1.5;
        CHECK(channelThrows(c), "6e level above 1 refused");
        c = base(); c.composite.pilot_level = std::nan("");
        CHECK(channelThrows(c), "6e NaN level refused");
        c = base(); c.freq_shift_hz = 96000.0;
        CHECK(channelThrows(c), "6e shift of half the sample rate refused");
        c = base(); c.freq_shift_hz = -100000.0;
        CHECK(channelThrows(c), "6e shift beyond half the sample rate refused");
        c = base(); c.freq_shift_hz = 1000.0; c.sample_rate_hz = 0.0;
        CHECK(channelThrows(c), "6e shift with no sample rate refused");
        c = base(); c.fm_noise_density = 1e-3; c.fm_noise_ref_hz = 0.0;
        CHECK(channelThrows(c), "6e rising noise with no reference frequency refused");
        c = base(); c.fm_noise_density = 1e-3; c.fm_noise_ref_hz = 96000.0;
        CHECK(channelThrows(c), "6e rising noise with the reference at half the rate refused");
        c = base(); c.fm_noise_density = -1e-3; c.fm_noise_ref_hz = 10000.0;
        CHECK(channelThrows(c), "6e negative noise density refused");
    }
}

// ---------------------------------------------------------------------------
// 7. Burst start: key-up lead-in and ramp, squelch delay line, AGC seed and hold
// ---------------------------------------------------------------------------
//
// CarrierTx -> SoundcardModem (key-up on) -> white noise on the real stream ->
// SoundcardModem (AGC on, held and released by the receiver's gainShouldHold() as the
// engine does; squelch armed where the burst is far enough above the noise to
// be detected) -> CarrierRx, one burst of 24 frames of the stream air
// interface after a random stretch of idle noise, repeated (the receiver needs
// five frames at the least to tune in; it holds them and decodes them after).
// Each burst is a transmission of its own (CarrierTx::reset), and a frame counts
// as decoded when it completes a codeword and none of its codewords fails or
// is lost. The noise is the Es/N0 per data cell of the mode's
// 1 % codeword-loss point through OFDM plus 3 dB; those points
// (carrier_link_test_common.hpp, kLoss1: --ofdmloss, 400 codewords or 60 frames a point,
// 0.5 dB steps, default receiver) are 2.38 dB for QPSK 1/2 and 14.93 dB for
// 64-QAM 2/3. The conversion to the noise of the real passband stream follows
// carrier_link_test_common.hpp's sigma2For: baseband noise variance
// P N / (carriers Es/N0), and the real stream carries a quarter of it
// (the mixer pair keeps a tone's amplitude and the real signal has half the
// baseband power).

namespace {

struct BurstMode { const char* name; Modulation mod; FECRate rate; double loss1_db; };

constexpr double kBurstMarginDb = 3.0;
constexpr size_t kBurstFrames   = 24;
constexpr size_t kBurstTrailing = 6500;   // noise after the burst (> squelch hold)
constexpr size_t kBurstChunk    = 8192;   // samples handed to a modem between reads
constexpr double kBurstTxRms    = 0.031622777;   // real passband RMS: -30 dBFS
constexpr double kBurstSqMinDb  = 10.0;   // least burst-over-floor the gate follows reliably
constexpr size_t kBurstCount    = 60;
// Bursts of case 7a. 60 bursts hid a loss of 4 % of the bursts (a lock on a
// peak of the short block's tail when the key-up lead-in made the plateau's
// start early: 287 of 300 first frames with the lead-in against 300 of 300 without
// it, 261 of 300 for 64-QAM 2/3, while 60 bursts read 56 to 58 of 60 and the gates
// passed). 300 bursts show a 4 % loss at 12 bursts; the case takes about 30 s.
constexpr size_t kBurstCountFirst = 300;

struct BurstArm {
    bool ramp      = false;   // key-up ramp on the transmitting modem
    bool lead_in   = true;    // with the ramp: the lead-in (off: ramp the buffer in place)
    bool squelch   = false;   // arm the receiving modem's squelch if the burst can be detected
    bool agc_fixed = false;   // the AGC never moves from its initial gain
};

struct BurstBench {
    OFDMParams        ofdm;
    CarrierLinkConfig lc;
    ModemConfig       txc, rxc;
    BurstArm          arm;
    double            gain = 1.0;       // baseband scale giving kBurstTxRms
    double            sigma_r = 0.0;    // real-stream noise std
    double            burst_db = 0.0;   // burst power over the idle noise power, dB
    bool              sq_armed = false;
    std::unique_ptr<CarrierTx>      tx;
    std::unique_ptr<CarrierRx>      rx;
    std::unique_ptr<SoundcardModem> txm, rxm;
    std::mt19937                    rng{0xB0057u};
    bool                            agc_on = false;

    BurstBench(const BurstMode& m, const BurstArm& a, double esn0_db, uint32_t seed)
        : arm(a) {
        rng.seed(seed);
        ofdm.fft_size     = 256;
        ofdm.sample_rate  = 48000;
        ofdm.target_bw_hz = 19200.f;
        const int mode = linkModeIndex(m.mod, m.rate, 1);
        if (mode < 0) throw std::runtime_error("burst test: mode not in the table");
        CarrierModes modes;
        modes.declared = {static_cast<uint8_t>(mode)};
        lc = makeCarrierLinkConfig(ofdm, modes);
        lc.tx_mode = static_cast<uint8_t>(mode);
        const std::string why = validateCarrierLinkConfig(lc);
        if (!why.empty()) throw std::runtime_error("burst test: " + why);

        // Power of a burst's frames and preambles, for the level and the noise.
        CarrierTx ref(lc);
        topUp(ref);
        ComplexBuf x;
        for (size_t f = 0; f < kBurstFrames; ++f) ref.emitFrame(x);
        double p = 0.0;
        for (const ComplexSample& s : x) p += static_cast<double>(std::norm(s));
        p /= static_cast<double>(x.size());
        // Real RMS = sqrt(baseband power / 2).
        gain = kBurstTxRms * std::sqrt(2.0 / p);
        const double pb = p * gain * gain;
        const SubcarrierAllocation al = computeAllocation(lc.ofdm);
        const double gp = std::pow(10.0, lc.ofdm.pilot_boost_db / 10.0);
        const double carriers = static_cast<double>(al.dataCount()) +
                                gp * static_cast<double>(al.pilotCount());
        const double sigma_b2 = pb * static_cast<double>(lc.ofdm.fft_size) /
                                (carriers * std::pow(10.0, esn0_db / 10.0));
        sigma_r  = std::sqrt(sigma_b2 / 4.0);
        burst_db = 10.0 * std::log10(1.0 + kBurstTxRms * kBurstTxRms / (sigma_r * sigma_r));

        txc.sample_rate     = 48000;
        txc.center_freq     = 12000.f;
        txc.signal_bw       = 19200.f;
        txc.loopback        = true;
        txc.enable_tx_ramp  = a.ramp;
        txc.enable_tx_lead_in = a.lead_in;
        txc.tx_ramp_samples = std::max<uint32_t>(64, 48000 / 200);   // as the engine
        rxc = txc;
        rxc.enable_tx_ramp = false;
        // The gate can only follow a burst that stands clear of the floor:
        // the EMA of the idle power scatters about 1 dB and the gate closes
        // only after hold_samples consecutive samples below the close
        // threshold, so that threshold sits well clear of the scatter (3.5
        // dB above the floor) and the open threshold 1 dB above it.
        sq_armed = a.squelch && burst_db >= kBurstSqMinDb;
        rxc.enable_rx_squelch = sq_armed;
        const float l0 = static_cast<float>(10.0 * std::log10(sigma_r * sigma_r));
        rxc.squelch.open_threshold_db  = l0 + 4.5f;
        rxc.squelch.close_threshold_db = l0 + 3.5f;
        rxc.squelch.hold_samples       = 2400;
        tx  = std::make_unique<CarrierTx>(lc);
        rx  = std::make_unique<CarrierRx>(lc);
        txm = std::make_unique<SoundcardModem>(txc, lc.ofdm);
        rxm = std::make_unique<SoundcardModem>(rxc, lc.ofdm);
    }

    void topUp(CarrierTx& t) {
        std::uniform_int_distribution<int> byte(0, 255);
        while (t.queuedBytes() < 2 * t.framePayloadBytes() + 64) {
            std::vector<uint8_t> d(200);
            for (auto& v : d) v = static_cast<uint8_t>(byte(rng));
            if (!t.push(0, d.data(), d.size())) break;
        }
    }

    /// Frames of one burst, scaled, as emitFrame() hands them to transmit().
    std::vector<ComplexBuf> burstFrames() {
        tx->reset();
        topUp(*tx);
        std::vector<ComplexBuf> out;
        for (size_t f = 0; f < kBurstFrames; ++f) {
            ComplexBuf b;
            topUp(*tx);
            tx->emitFrame(b);
            for (ComplexSample& s : b) s *= static_cast<float>(gain);
            out.push_back(std::move(b));
        }
        return out;
    }

    /// Transmit one burst (key-up to key-off) and return the real passband it made.
    std::vector<float> keyedBurst(SoundcardModem& m, const std::vector<ComplexBuf>& frames) {
        std::vector<float> sent;
        for (const ComplexBuf& f : frames) { m.transmit(f); drainRaw(m, sent); }
        m.endTransmission();
        drainRaw(m, sent);
        return sent;
    }

    // The loopback ring holds 2 s, less than a burst: it is read after every
    // frame.
    static void drainRaw(SoundcardModem& m, std::vector<float>& out) {
        const size_t have = out.size();
        out.resize(have + m.loopbackRingAvailable());
        out.resize(have + m.receiveRaw(out.data() + have, out.size() - have));
    }

    /// The burst after `idle` samples of noise and before kBurstTrailing more,
    /// handed to the receiving modem a chunk at a time; `read` takes what the
    /// modem has after each chunk.
    template <class Read>
    void airBurst(const std::vector<float>& sent, size_t idle, Read read) {
        std::normal_distribution<float> nd(0.f, static_cast<float>(sigma_r));
        std::vector<float> air(idle + sent.size() + kBurstTrailing);
        for (float& v : air) v = nd(rng);
        for (size_t i = 0; i < sent.size(); ++i) air[idle + i] += sent[i];
        for (size_t a = 0; a < air.size(); a += kBurstChunk) {
            rxm->transmitRaw(air.data() + a, std::min(kBurstChunk, air.size() - a));
            read();
        }
    }
};

struct BurstOutcome {
    bool   first_ok = false;     // the first frame after key-up decoded every codeword
    size_t later_ok = 0;         // of the frames after the first, how many did
    size_t later_n  = 0;
    size_t frames_ok = 0;
    bool   locked   = false;     // the receiver acquired the burst
    float  window_delay = 0.f;   // its window delay when it locked, samples
};

// One burst through the bench after `idle` samples of noise.
BurstOutcome runBurst(BurstBench& b, size_t idle) {
    b.rx->dropLock();
    b.rxm->agcLock(b.arm.agc_fixed);
    b.agc_on = b.arm.agc_fixed;
    b.rx->takeFrames();

    const std::vector<float> sent = b.keyedBurst(*b.txm, b.burstFrames());
    BurstOutcome o;
    b.airBurst(sent, idle, [&] {
        for (;;) {
            ComplexBuf bb = b.rxm->receive(1024);
            if (bb.empty()) break;
            b.rx->process(bb.data(), bb.size());
            const bool locked = b.rx->state() == CarrierRxState::Locked;
            if (locked && !o.locked) { o.locked = true; o.window_delay = b.rx->windowDelaySamples(); }
            const bool hold = b.rx->gainShouldHold();   // from the first sign of a signal
            if (!b.arm.agc_fixed && hold != b.agc_on) { b.rxm->agcLock(hold); b.agc_on = hold; }
        }
    });
    const std::vector<CarrierRxFrame> fr = b.rx->takeFrames();
    // Counter 0 is the burst's first frame; a frame received twice counts once.
    std::vector<bool> seen(kBurstFrames, false);
    for (const CarrierRxFrame& f : fr) {
        const size_t i = f.counter;
        if (i >= kBurstFrames || seen[i]) continue;
        seen[i] = true;
        const AirStreamFrameReport& r = f.stream;
        const bool ok = r.accepted && r.completed > 0 && r.decoded == r.completed;
        if (i == 0) o.first_ok = ok && f.had_preamble;
        else if (ok) ++o.later_ok;
        if (ok) ++o.frames_ok;
    }
    o.later_n = kBurstFrames - 1;
    return o;
}

struct BurstStats {
    size_t bursts = 0, first_ok = 0, all_ok = 0, later_ok = 0, later_n = 0, locked = 0;
    double delay_sum = 0.0;
    double laterShare() const { return later_n ? static_cast<double>(later_ok) / static_cast<double>(later_n) : 0.0; }
};

BurstStats burstSeries(const BurstMode& m, const BurstArm& arm, double margin_db,
                       size_t n, uint32_t seed, bool* sq_armed = nullptr,
                       double* burst_db = nullptr) {
    BurstBench b(m, arm, m.loss1_db + margin_db, seed);
    if (sq_armed) *sq_armed = b.sq_armed;
    if (burst_db) *burst_db = b.burst_db;
    std::mt19937 idle_rng(seed ^ 0x1D1Eu);
    std::uniform_int_distribution<size_t> idle(2000, 9000);   // random start phase
    // One burst to bring the receiver's level estimates to the idle noise.
    runBurst(b, 4000);
    BurstStats s;
    for (size_t i = 0; i < n; ++i) {
        const BurstOutcome o = runBurst(b, idle(idle_rng));
        ++s.bursts;
        if (o.first_ok) ++s.first_ok;
        if (o.frames_ok == kBurstFrames) ++s.all_ok;
        s.later_ok += o.later_ok;
        s.later_n  += o.later_n;
        if (o.locked) { ++s.locked; s.delay_sum += static_cast<double>(o.window_delay); }
    }
    return s;
}

/// The first frame decodes as often as the frames after it do (a share of the
/// run's own bursts; two bursts of slack is the binomial scatter of 60 trials
/// near certainty).
bool firstAsGoodAsLater(const BurstStats& s) {
    const double expect = s.laterShare() * static_cast<double>(s.bursts);
    return static_cast<double>(s.first_ok) + 2.0 >= expect;
}

double rmsOf(const std::vector<float>& v, size_t a, size_t b) {
    double e = 0.0;
    for (size_t i = a; i < b; ++i) e += static_cast<double>(v[i]) * v[i];
    return std::sqrt(e / static_cast<double>(std::max<size_t>(1, b - a)));
}

// Cases 7a and 7b for one mode, each part an entry of its own: 7a, 7b (the AGC
// held), and the pair of series at the lower margin that shows the bench can
// tell the arms apart.
enum class FirstPart { KeyUp, AgcHeld, Discriminate };

void testBurstFirstFrame(const BurstMode& m, FirstPart part) {
    BurstArm before;                                    // no ramp, no squelch, AGC as the engine runs it
    BurstArm rig;   rig.ramp = true; rig.squelch = true;  // lead-in, squelch delay, AGC seed and hold
    char msg[240];
    if (part == FirstPart::AgcHeld) {
        BurstArm held;  held.agc_fixed = true;          // no key-up measures, the AGC never moves
        const BurstStats h = burstSeries(m, held, kBurstMarginDb, kBurstCountFirst, 0xFE05u);
        std::printf("  %s at its 1 %% point + %.0f dB, AGC held: first frame %zu/%zu, later frames %.1f %%\n",
                    m.name, kBurstMarginDb, h.first_ok, h.bursts, 100.0 * h.laterShare());
        std::snprintf(msg, sizeof(msg),
                      "7b %s: with the AGC held fixed the first frame decodes as often as the later frames with no key-up measures at all (%zu of %zu against %.0f %%)",
                      m.name, h.first_ok, h.bursts, 100.0 * h.laterShare());
        CHECK(firstAsGoodAsLater(h), msg);
        return;
    }
    if (part == FirstPart::Discriminate) {
        // The bench must be able to tell the arms apart. At the 1 % point
        // + 3 dB the arms were 37 of 60 against 60 of 60 while the search
        // window was three preambles (the lock came late, the first frame
        // passed through a moving gain); with the window of one and a half
        // preambles every arm decodes 300 of 300, so the comparison is
        // made at a lower margin where the first frame is at risk.
        // At -0.5 dB the first-frame gap is 0 against 175 of 300 while the later
        // frames are alike (52.6 and 56.9 %), so the gap is the measures', not
        // the level. 100 bursts each are enough for a gap of that size, and the
        // gate keeps its ten bursts.
        constexpr double kDiscMarginDb = -0.5;
        const BurstStats a0 = burstSeries(m, before, kDiscMarginDb, kBurstCount * 100 / 60, 0xFE05u);
        const BurstStats r0 = burstSeries(m, rig,    kDiscMarginDb, kBurstCount * 100 / 60, 0xFE05u);
        std::printf("    at %.1f dB: first frame engine AGC, no ramp %zu/%zu (later frames %.1f %%) | lead-in, squelch, AGC seed and hold %zu/%zu (later frames %.1f %%)\n",
                    kDiscMarginDb, a0.first_ok, a0.bursts, 100.0 * a0.laterShare(), r0.first_ok, r0.bursts, 100.0 * r0.laterShare());
        std::snprintf(msg, sizeof(msg),
                      "7a %s: the bench tells the arms apart (first frame %zu of %zu with no key-up measures, %zu with them, at %.1f dB)",
                      m.name, a0.first_ok, a0.bursts, r0.first_ok, kDiscMarginDb);
        CHECK(r0.first_ok >= a0.first_ok + 10, msg);
        return;
    }
        bool sq = false; double bdb = 0.0;
    const BurstStats a = burstSeries(m, before, kBurstMarginDb, kBurstCountFirst, 0xFE05u);
    const BurstStats r = burstSeries(m, rig,    kBurstMarginDb, kBurstCountFirst, 0xFE05u, &sq, &bdb);
    std::printf("  %s at its 1 %% point + %.0f dB, %zu bursts (frames after the first decode in %.0f %%; "
                "burst %.1f dB over the idle noise, squelch %s):\n"
                "    first frame after key-up: engine AGC, no ramp, no squelch %zu/%zu | "
                "lead-in%s, AGC seed and hold %zu/%zu\n",
                m.name, kBurstMarginDb, r.bursts, 100.0 * r.laterShare(), bdb,
                sq ? "armed" : "not usable (burst below the detection floor)",
                a.first_ok, a.bursts, sq ? ", squelch" : "", r.first_ok, r.bursts);
    std::snprintf(msg, sizeof(msg),
                  "7a %s: with the lead-in and AGC seed and hold the first frame after key-up decodes as often as the later frames (%zu of %zu against %.0f %%)",
                  m.name, r.first_ok, r.bursts, 100.0 * r.laterShare());
    CHECK(firstAsGoodAsLater(r), msg);
    // The share check compares the first frame with the later ones of the
    // same run, and a burst that is lost whole (a lock in the wrong place)
    // takes the later frames with it, so a 4 % loss of bursts passed it
    // (287 of 300 first frames, later frames 96 %). At 3 dB over the 1 %
    // point every arm decodes every first frame, 300 of 300 for both orders
    // (measured), so the gate is a floor: at most 1 % of the bursts lose
    // their first frame, and the later frames decode in at least 99 %.
    std::snprintf(msg, sizeof(msg),
                  "7a %s: at the 1 %% point + 3 dB the lead-in arm decodes the first frame in at least 99 %% of the bursts (%zu of %zu) and the later frames in at least 99 %% (%.1f %%)",
                  m.name, r.first_ok, r.bursts, 100.0 * r.laterShare());
    CHECK(r.first_ok * 100 >= r.bursts * 99 && r.laterShare() >= 0.99, msg);
    // The QPSK arms all decode 60 of 60 at the 1 % point + 3 dB, and at every
    // margin from + 1 dB to - 1 dB (60/60/60 at +1 and 0 dB; 45, 46, and 47 of 60 at
    // - 1 dB, the same share as the later frames; none at - 2 dB, measured with
    // 60 bursts each): QPSK 1/2 is not sensitive to the first-frame measures, so
    // the share check above cannot fail for it on a regression of the lead-in or
    // the AGC seed. What can fail for every order is a key-up that decodes fewer
    // first frames than no key-up measures at all, and (64-QAM, 37 of 60 without
    // the measures against 60 with them) the bench losing the power to tell the
    // two apart.
    std::snprintf(msg, sizeof(msg),
                  "7a %s: the key-up measures never decode fewer first frames than none at all (%zu against %zu of %zu)",
                  m.name, r.first_ok, a.first_ok, a.bursts);
    CHECK(r.first_ok + 2 >= a.first_ok, msg);
}

// The passband a key-up and key-off make carries every frame sample at the
// level an unramped modem gives it, repeated key-ups make the same burst, and
// nothing in a burst but the lead-in is added.
void testBurstKeying() {
    const BurstMode m{"64-QAM 2/3", Modulation::QAM64, FECRate::Rate_2_3, 14.93};
    BurstArm arm; arm.ramp = true;
    BurstBench b(m, arm, 90.0, 0x5EED5u);
    const std::vector<ComplexBuf> frames = b.burstFrames();
    size_t total = 0;
    for (const ComplexBuf& f : frames) total += f.size();

    ModemConfig refc = b.txc;
    refc.enable_tx_ramp = false;
    SoundcardModem refm(refc, b.lc.ofdm);
    std::vector<float> ref;
    for (const ComplexBuf& f : frames) { refm.transmit(f); BurstBench::drainRaw(refm, ref); }

    const size_t lead = b.txm->txLeadInSamples();
    const size_t out  = b.txm->txLeadOutSamples();
    const size_t ramp = b.txm->txRampSamples();
    // The converter filters of the reference start from nothing: their first
    // `span` outputs are a start-up transient the keyed path never shows.
    const size_t span = out - ramp;
    const double ref_rms = rmsOf(ref, span, ref.size());

    std::vector<std::vector<float>> seg;
    for (int k = 0; k < 3; ++k) seg.push_back(b.keyedBurst(*b.txm, frames));

    CHECK(ref.size() == total, "7c an unramped modem emits one passband sample per baseband sample at equal rates");
    CHECK(lead >= ramp + span,
          "7c the lead-in covers the ramp and the converter filters' start-up");
    bool sized = true, same = true, equal = true, quiet = true;
    double worst = 0.0, worst_rep = 0.0;
    for (size_t k = 0; k < seg.size(); ++k) {
        if (seg[k].size() != lead + total + out) { sized = false; continue; }
        for (size_t i = span; i < total; ++i)
            worst = std::max(worst, std::fabs(static_cast<double>(seg[k][lead + i]) - ref[i]));
        for (size_t i = 0; i < seg[k].size() && k > 0; ++i)
            worst_rep = std::max(worst_rep, std::fabs(static_cast<double>(seg[k][i]) - seg[0][i]));
        double peak = 0.0;
        for (float v : seg[k]) peak = std::max(peak, static_cast<double>(std::fabs(v)));
        for (size_t i = 0; i < 4; ++i)
            if (std::fabs(seg[k][i]) > 0.02 * peak || std::fabs(seg[k][seg[k].size() - 1 - i]) > 0.02 * peak)
                quiet = false;
    }
    equal = worst <= 1e-4 * ref_rms;
    same  = worst_rep <= 1e-6;
    char msg[240];
    std::snprintf(msg, sizeof(msg), "7c each key-up and key-off emits the lead-in, the frames, and the lead-out and nothing else (lead-in %zu, lead-out %zu samples)", lead, out);
    CHECK(sized, msg);
    std::snprintf(msg, sizeof(msg), "7d every frame and preamble sample leaves at the unramped level: largest difference from the unramped modem %.2e of its RMS (limit 1e-4)", ref_rms > 0.0 ? worst / ref_rms : 0.0);
    CHECK(equal, msg);
    std::snprintf(msg, sizeof(msg), "7e three key-ups in a row make identical bursts (largest difference %.1e)", worst_rep);
    CHECK(same, msg);
    CHECK(quiet, "7e the carrier starts and ends at silence: the first and last four samples are under 2 % of the peak");
    CHECK(b.txm->keyUpsWithoutLeadIn() == 0, "7e no key-up had to fall back to ramping the buffer in place");
}

// The burst's level through the converters, preamble against the frames after
// it: noiseless, no squelch, a fixed AGC gain, so only the converters speak.
double burstWindowSpreadDb(bool lead_in, size_t* pre_len_out) {
    const BurstMode m{"64-QAM 2/3", Modulation::QAM64, FECRate::Rate_2_3, 14.93};
    BurstArm arm; arm.ramp = true; arm.lead_in = lead_in; arm.agc_fixed = true;
    BurstBench b(m, arm, 90.0, 0xA11CEu);
    const std::vector<ComplexBuf> frames = b.burstFrames();
    ComplexBuf ref;
    for (const ComplexBuf& f : frames) ref.insert(ref.end(), f.begin(), f.end());
    const std::vector<float> sent = b.keyedBurst(*b.txm, frames);
    const size_t idle = 3000;
    b.rxm->agcLock(true);
    std::vector<float> air(idle + sent.size() + 4000, 0.f);
    for (size_t i = 0; i < sent.size(); ++i) air[idle + i] = sent[i];
    ComplexBuf rx;
    for (size_t a = 0; a < air.size(); a += kBurstChunk) {
        b.rxm->transmitRaw(air.data() + a, std::min(kBurstChunk, air.size() - a));
        for (;;) {
            ComplexBuf bb = b.rxm->receive(1024);
            if (bb.empty()) break;
            rx.insert(rx.end(), bb.begin(), bb.end());
        }
    }
    // Where the preamble sits in what the receiver delivers: the lag that
    // lines the first 1024 reference samples up with the output.
    const size_t Lc = 1024;
    size_t best = 0; double bv = -1.0;
    for (size_t lag = idle; lag < idle + b.txm->txLeadInSamples() + 800 && lag + Lc < rx.size(); ++lag) {
        ComplexSample acc(0.f, 0.f);
        for (size_t i = 0; i < Lc; ++i) acc += rx[lag + i] * std::conj(ref[i]);
        if (std::abs(acc) > bv) { bv = std::abs(acc); best = lag; }
    }
    const size_t pre = carrierPreambleSamples(b.lc);
    if (pre_len_out) *pre_len_out = pre;
    auto energy = [](const ComplexBuf& v, size_t a, size_t n) {
        double e = 0.0; for (size_t i = 0; i < n; ++i) e += static_cast<double>(std::norm(v[a + i])); return e; };
    const size_t f0 = frames[0].size();
    // Steady state: the whole second frame.
    const double g_ss = 10.0 * std::log10(energy(rx, best + f0, frames[1].size()) /
                                          energy(ref, f0, frames[1].size()));
    const size_t W = 64;
    double spread = 0.0;
    for (size_t a = 0; a + W <= pre; a += W) {
        const double g = 10.0 * std::log10(energy(rx, best + a, W) / energy(ref, a, W));
        spread = std::max(spread, std::fabs(g - g_ss));
    }
    return spread;
}

void testBurstPreambleLevel() {
    size_t pre = 0;
    const double with_lead = burstWindowSpreadDb(true, &pre);
    const double without   = burstWindowSpreadDb(false, nullptr);
    char msg[240];
    std::snprintf(msg, sizeof(msg),
                  "7f every 64-sample window of the %zu-sample preamble reaches the receiver within 0.1 dB of the frames' gain: largest deviation %.3f dB with the lead-in (%.3f dB ramping the buffer in place)",
                  pre, with_lead, without);
    CHECK(with_lead <= 0.1, msg);
}

// Squelch armed, the AGC seeded when the gate opens and held until the gate
// closes: one seed a burst, and the gain does not move from the seed to the
// end of the hold. The hold lasts SoundcardModem::kBurstHoldSeconds (2 s) at
// the most, and the burst here is longer (4.7 s), so the hold covers the first
// preamble and the frames of the first 2 s; after that the gain is the AGC's
// (the engine holds it from the receiver's lock).
void testBurstAgcHold() {
    const BurstMode m{"64-QAM 2/3", Modulation::QAM64, FECRate::Rate_2_3, 14.93};
    BurstArm arm; arm.ramp = true; arm.squelch = true;
    BurstBench b(m, arm, m.loss1_db + kBurstMarginDb, 0xA6C01u);
    CHECK(b.sq_armed, "7g the squelch arms at the 64-QAM 2/3 operating point");
    std::mt19937 idle_rng(0x1D1E5u);
    std::uniform_int_distribution<size_t> idle_d(2000, 9000);
    const size_t block = 256;
    double worst_spread = 0.0;
    size_t bursts_seeded = 0, early = 0, covered = 0, n = 20;
    for (size_t k = 0; k < n; ++k) {
        const size_t idle = idle_d(idle_rng);
        const std::vector<float> sent = b.keyedBurst(*b.txm, b.burstFrames());
        const uint64_t seeds0 = b.rxm->burstSeeds();
        b.rxm->agcLock(false);
        size_t i = 0, first_hold = 0, last_hold = 0;
        bool any = false;
        float gmin = 1e9f, gmax = -1e9f;
        static_assert(kBurstChunk % 256 == 0, "every block read is a whole one");
        b.airBurst(sent, idle, [&] {
            for (;; ++i) {
                ComplexBuf bb = b.rxm->receive(block);
                if (bb.empty()) break;
                if (b.rxm->agcBurstHold()) {
                    if (!any) { any = true; first_hold = i; }
                    last_hold = i;
                    gmin = std::min(gmin, b.rxm->agcGainDB());
                    gmax = std::max(gmax, b.rxm->agcGainDB());
                }
            }
        });
        if (b.rxm->burstSeeds() == seeds0 + 1) ++bursts_seeded;
        if (any) {
            worst_spread = std::max(worst_spread, static_cast<double>(gmax - gmin));
            // Hold in place before the burst's first long training symbol (a
            // lead-in and a short block after the burst's first sample) ...
            if (first_hold * block <= idle + b.txm->txLeadInSamples()) ++early;
            // ... and for the whole of the hold's time (a burst of this length
            // outlasts it), or to the end of a burst shorter than that.
            const size_t held = (last_hold + 1 - first_hold) * block;
            const size_t full = static_cast<size_t>(SoundcardModem::kBurstHoldSeconds * 48000.0);
            if ((last_hold + 1) * block >= idle + sent.size() || (held >= full && held < full + 2 * block))
                ++covered;
        }
    }
    char msg[240];
    std::snprintf(msg, sizeof(msg), "7g the AGC is seeded once in each of %zu bursts (%zu were)", n, bursts_seeded);
    CHECK(bursts_seeded == n, msg);
    std::snprintf(msg, sizeof(msg), "7g the AGC gain does not move while the burst hold is on: largest spread %.4f dB", worst_spread);
    CHECK(worst_spread < 0.001, msg);
    std::snprintf(msg, sizeof(msg), "7g the hold is on before the first long training symbol (%zu of %zu bursts) and lasts its 2 s or to the end of the burst (%zu of %zu)", early, n, covered, n);
    CHECK(early == n && covered == n, msg);
}

// A step into the squelch's delay line comes out the same number of samples
// later wherever the burst starts and however the capture is chunked.
void testSquelchDelayConstant() {
    OFDMParams ofdm; ofdm.fft_size = 256; ofdm.sample_rate = 48000; ofdm.target_bw_hz = 19200.f;
    ModemConfig c;
    c.sample_rate = 48000; c.center_freq = 12000.f; c.signal_bw = 19200.f;
    c.loopback = true; c.enable_rx_squelch = true;
    const double pi = 3.14159265358979323846;
    struct Run { size_t start, chunk; };
    const Run runs[] = {{3001, 1024}, {3500, 333}, {5123, 1024}, {4097, 97}};
    std::vector<long> delays;
    size_t D = 0;
    for (const Run& r : runs) {
        SoundcardModem m(c, ofdm);
        D = m.squelchDelaySamples();
        m.agcLock(true);
        std::vector<float> x(r.start + 6000, 0.f);
        for (size_t i = r.start; i < x.size(); ++i)
            x[i] = static_cast<float>(0.1 * std::cos(2.0 * pi * 12000.0 * static_cast<double>(i) / 48000.0));
        m.transmitRaw(x.data(), x.size());
        ComplexBuf out;
        for (;;) {
            ComplexBuf bb = m.receive(r.chunk);
            if (bb.empty()) break;
            out.insert(out.end(), bb.begin(), bb.end());
        }
        const double steady = std::abs(out[out.size() - 500]);
        long onset = -1;
        for (size_t i = 0; i < out.size(); ++i)
            if (std::abs(out[i]) > 0.5 * steady) { onset = static_cast<long>(i); break; }
        delays.push_back(onset - static_cast<long>(r.start));
    }
    // The onset is where the envelope first passes half its final value; the
    // converter filters' rise crosses that level at a sample that moves by one
    // with the tone's phase at the start, so one sample is the resolution.
    const long lo = *std::min_element(delays.begin(), delays.end());
    const long hi = *std::max_element(delays.begin(), delays.end());
    const bool same = hi - lo <= 1;
    char msg[240];
    std::snprintf(msg, sizeof(msg), "7h the squelch delay does not depend on where the burst starts or how the capture is chunked: %ld to %ld samples (line %zu plus the converters' delay; resolution one sample)",
                  lo, hi, D);
    CHECK(same && lo >= static_cast<long>(D), msg);
}

// Lead-in against ramping the buffer in place, at the mode's own 1 % point
// with no margin: the share of bursts the receiver locks and decodes the first
// frame of, and where its window sits.
void testBurstLeadInThreshold() {
    const BurstMode m{"QPSK 1/2", Modulation::QPSK, FECRate::Rate_1_2, 2.38};
    BurstArm with; with.ramp = true;
    BurstArm without = with; without.lead_in = false;
    const BurstStats w = burstSeries(m, with,    0.0, kBurstCount, 0xFE06u);
    const BurstStats o = burstSeries(m, without, 0.0, kBurstCount, 0xFE06u);
    std::printf("  %s at its 1 %% point, %zu bursts: lead-in locks %zu, first frame %zu, mean window delay %.2f; "
                "ramp in place locks %zu, first frame %zu, mean window delay %.2f\n",
                m.name, w.bursts, w.locked, w.first_ok, w.locked ? w.delay_sum / static_cast<double>(w.locked) : 0.0,
                o.locked, o.first_ok, o.locked ? o.delay_sum / static_cast<double>(o.locked) : 0.0);
    char msg[240];
    std::snprintf(msg, sizeof(msg), "7i at threshold SNR the lead-in locks as often as ramping the buffer in place (%zu against %zu of %zu; two bursts of slack)",
                  w.locked, o.locked, w.bursts);
    CHECK(w.locked + 2 >= o.locked, msg);
    std::snprintf(msg, sizeof(msg), "7i at threshold SNR the first frame decodes as often with the lead-in (%zu against %zu of %zu; two bursts of slack)",
                  w.first_ok, o.first_ok, w.bursts);
    CHECK(w.first_ok + 2 >= o.first_ok, msg);
}

const BurstMode kBurstModes[] = {
    {"QPSK 1/2",   Modulation::QPSK,  FECRate::Rate_1_2, 2.38},
    {"64-QAM 2/3", Modulation::QAM64, FECRate::Rate_2_3, 14.93},
};

void testBurstStart() {
    std::printf("\n=== 7. Burst start ===\n");
    testBurstKeying();
    testBurstPreambleLevel();
    testBurstAgcHold();
    testSquelchDelayConstant();
    testBurstLeadInThreshold();
}

} // namespace

// The sections, each a ctest entry. With no name all of them run.
int main(int argc, char** argv) {
    const std::string only = argc > 1 ? argv[1] : "";
    bool ran = false;
    auto on = [&](const char* name) {
        const bool r = only.empty() || only == name;
        ran = ran || r;
        return r;
    };
    std::printf("=== Front-end regressions ===\n");
    if (on("front")) {
        testIQPlayer();
        testResamplerCarrierPlacement();
        testAgcBlocks();
        testAgcSquelchOpen();
        testConverterFilterPlan();
        testChannelImpairments();
    }
    if (on("burst")) testBurstStart();
    if (on("first_qpsk"))      testBurstFirstFrame(kBurstModes[0], FirstPart::KeyUp);
    if (on("first_qpsk_held")) testBurstFirstFrame(kBurstModes[0], FirstPart::AgcHeld);
    if (on("first_qam"))       testBurstFirstFrame(kBurstModes[1], FirstPart::KeyUp);
    if (on("first_qam_held"))  testBurstFirstFrame(kBurstModes[1], FirstPart::AgcHeld);
    if (on("first_qam_margin")) testBurstFirstFrame(kBurstModes[1], FirstPart::Discriminate);
    if (!ran) {
        std::printf("frontend_test: no section named %s\n", only.c_str());
        return 2;
    }
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
