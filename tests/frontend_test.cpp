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

#include <algorithm>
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

// Finalise a RIFF: patch the RIFF size and write the file.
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

// Amplitude of a real tone at `f` Hz (whole number of cycles analysed) and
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
    // Analyse the steady-state middle: 0.25 s, a whole number of cycles of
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
    char msg[360];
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

int main() {
    std::printf("=== Front-end regressions ===\n");
    testIQPlayer();
    testResamplerCarrierPlacement();
    testAgcBlocks();
    testAgcSquelchOpen();
    testConverterFilterPlan();
    testChannelImpairments();
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
