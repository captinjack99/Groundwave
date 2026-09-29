/**
 * @file window_offset_test.cpp
 * @brief FFT-window position tolerance across the whole cyclic prefix.
 *
 * A receiver never knows exactly where the symbol body starts: acquisition
 * lands the window somewhere inside the cyclic prefix, the fine-timing loop
 * deliberately parks it at the CP centre, and clock drift walks it around
 * from there. Any window that opens inside the CP sees the same symbol,
 * cyclically rotated, so on a clean channel the equalised constellation must
 * be exact wherever in the CP the window sits. The channel estimator has to
 * follow the resulting phase ramp across the band; before the run-based
 * estimator it did not, and a 16-sample early window at FFT 256 measured
 * +28.8 dB EVM against -137 dB at zero offset.
 *
 * For FFT 64, 256 and 1024 at 48 kHz, each at a 19.2 kHz and a 9.6 kHz target
 * band, the test sends a preamble and a block of 16-QAM symbols through the
 * modem's complex-baseband loopback and demodulates it with the window placed
 * 0, 1, ..., cp samples early (every position in the CP, the preamble taken
 * at the same offset as the payload, as a real receiver does). EVM is
 * measured against the TRANSMITTED constellation points, not hard decisions,
 * so a rotation or scale error cannot hide behind a correct slicer.
 *
 * Gates, per configuration and per offset:
 *   - EVM below -60 dB (a band-edge phase-ramp error of the kind this guards
 *     against is tens of dB above that);
 *   - EVM within 3 dB of the zero-offset EVM of the same configuration.
 *
 * The loopback carries complex white noise at a per-sample SNR of 100 dB
 * (the modem's own processLoopbackAWGN). Without it every EVM here is
 * float32 rounding, around -134 to -140 dB, and offset 0 reads 2 to 4 dB
 * better than every other offset for a reason unrelated to timing: the
 * window's delay phasor is exactly 1 there, so no trigonometric rounding
 * enters. Comparing rounding patterns is not the property under test. With
 * the noise every offset measures the same thing (about -100 dB), and any
 * offset-dependent distortion within about 97 dB of the signal still moves
 * the EVM of the offsets it affects by more than the 3 dB allowed.
 *
 * Run with:  ./window_offset_test
 * Exits non-zero if any assertion fails.
 */

#include "types.hpp"
#include "ofdm.hpp"
#include "symbol_mapper.hpp"
#include "soundcard_modem.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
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

constexpr double kEvmCeilingDb   = -60.0;
constexpr double kSpreadAllowDb  = 3.0;
constexpr size_t kPayloadSymbols = 24;
constexpr float  kLoopbackSnrDb  = 100.f;   // see the file header

struct Stream {
    ComplexBuf rx;          // what the receiver gets (preamble + payload)
    ComplexBuf tx_points;   // transmitted data-carrier points, in order
    size_t     pre_len = 0; // preamble length in samples
};

// Preamble + kPayloadSymbols of random 16-QAM through the complex loopback.
Stream buildStream(const OFDMParams& p, uint32_t seed) {
    Stream s;
    OFDMModulator mod(p);
    SymbolMapper  mapper(p.modulation);

    const size_t nd   = mod.dataSubcarriers();
    const size_t bits = nd * mapper.bitsPerSymbol() * kPayloadSymbols;
    std::vector<uint8_t> payload((bits + 7) / 8, 0);
    std::mt19937 rng(seed);
    for (auto& b : payload) b = static_cast<uint8_t>(rng() & 0xFF);
    mapper.mapBytes(payload.data(), bits, s.tx_points);

    ComplexBuf body;
    mod.modulateSymbols(s.tx_points.data(), s.tx_points.size(), body);
    const ComplexBuf pre = mod.generatePreamble();
    s.pre_len = pre.size();

    ModemConfig mc;
    mc.sample_rate      = p.sample_rate;
    mc.loopback         = false;
    mc.complex_loopback = true;
    SoundcardModem modem(mc, p);
    modem.transmit(pre);
    modem.transmit(body);
    modem.processLoopbackAWGN(kLoopbackSnrDb, seed ^ 0xA5A5A5A5u);
    s.rx = modem.receive(pre.size() + body.size());
    return s;
}

// Demodulate with the FFT window `shift` samples early (inside the CP) and
// return the EVM in dB against the transmitted points. Returns +999 when the
// receiver refuses the stream or delivers the wrong number of symbols.
double evmAtShift(const OFDMParams& p, const Stream& s, size_t shift) {
    const size_t sym_len     = p.symbolLength();
    const size_t short_total = 10 * (p.fft_size / 4);
    if (shift > short_total || s.rx.size() < s.pre_len + kPayloadSymbols * sym_len)
        return 999.0;

    OFDMDemodulator demod(p);
    const size_t long_start = short_total - shift;
    ComplexBuf longp(s.rx.begin() + static_cast<ptrdiff_t>(long_start),
                     s.rx.begin() + static_cast<ptrdiff_t>(long_start + 2 * sym_len));
    if (!demod.processPreamble(longp)) return 999.0;

    const size_t nd = demod.allocation().dataCount();
    double err = 0.0, ref = 0.0;
    size_t got = 0;
    for (size_t k = 0; k < kPayloadSymbols; ++k) {
        const size_t off = s.pre_len + k * sym_len - shift;
        ComplexBuf one(s.rx.begin() + static_cast<ptrdiff_t>(off),
                       s.rx.begin() + static_cast<ptrdiff_t>(off + sym_len));
        ComplexBuf d;
        if (!demod.demodulate(one, d) || d.size() != nd) return 999.0;
        for (size_t i = 0; i < nd; ++i) {
            const ComplexSample x = s.tx_points[k * nd + i];
            err += static_cast<double>(std::norm(d[i] - x));
            ref += static_cast<double>(std::norm(x));
        }
        got += nd;
    }
    if (got != s.tx_points.size() || ref <= 0.0) return 999.0;
    // A perfect result is exactly zero error; floor it so the log is finite.
    return 10.0 * std::log10(std::max(err / ref, 1e-30));
}

void runConfig(uint16_t fft, float bw) {
    OFDMParams p;
    p.fft_size      = fft;
    p.sample_rate   = 48000;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;
    p.modulation    = Modulation::QAM16;
    p.target_bw_hz  = bw;

    const size_t cp = p.cpLength();
    const Stream s  = buildStream(p, 0x5EED0000u + fft + static_cast<uint32_t>(bw));

    std::vector<double> evm(cp + 1, 999.0);
    for (size_t sh = 0; sh <= cp; ++sh) evm[sh] = evmAtShift(p, s, sh);

    double worst = -1e9, best = 1e9;
    size_t worst_at = 0, over_ceiling = 0, over_spread = 0;
    for (size_t sh = 0; sh <= cp; ++sh) {
        if (evm[sh] > worst) { worst = evm[sh]; worst_at = sh; }
        best = std::min(best, evm[sh]);
        if (evm[sh] >= kEvmCeilingDb) ++over_ceiling;
        if (evm[sh] > evm[0] + kSpreadAllowDb) ++over_spread;
    }
    std::printf("\n  FFT %4u / %5.0f Hz (cp %zu): EVM at offset 0 = %.1f dB, "
                "best %.1f, worst %.1f dB at offset %zu\n",
                fft, static_cast<double>(bw), cp, evm[0], best, worst, worst_at);
    std::printf("    offsets 0,cp/4,cp/2,3cp/4,cp: %.1f %.1f %.1f %.1f %.1f dB\n",
                evm[0], evm[cp / 4], evm[cp / 2], evm[3 * cp / 4], evm[cp]);

    char msg[200];
    std::snprintf(msg, sizeof(msg),
                  "FFT %u / %.0f Hz: EVM < %.0f dB at all %zu window offsets "
                  "0..%zu (%zu over)",
                  fft, static_cast<double>(bw), kEvmCeilingDb, cp + 1, cp,
                  over_ceiling);
    CHECK(over_ceiling == 0, msg);
    std::snprintf(msg, sizeof(msg),
                  "FFT %u / %.0f Hz: every offset within %.0f dB of offset 0 "
                  "(%zu outside, worst %+.1f dB)",
                  fft, static_cast<double>(bw), kSpreadAllowDb, over_spread,
                  worst - evm[0]);
    CHECK(over_spread == 0, msg);
}

} // namespace

int main() {
    std::printf("=== FFT window position tolerance (complex loopback) ===\n");
    for (uint16_t fft : {uint16_t(64), uint16_t(256), uint16_t(1024)})
        for (float bw : {19200.f, 9600.f})
            runConfig(fft, bw);
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
