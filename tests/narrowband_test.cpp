/**
 * @file narrowband_test.cpp
 * @brief Narrow-band configurations decode on the real-IF path.
 *
 * Narrow allocations have short cyclic prefixes (8 samples at FFT 64, 32 at
 * FFT 256) and sit close to the converter filters' transition bands, which
 * is where the real-IF path used to break down while complex loopback stayed
 * exact: with 129-tap converter filters designed against signal_bw, FFT 256 /
 * 4.8 kHz measured -13.0 dB EVM and FFT 64 / 9.6 kHz +0.5 dB — nothing
 * decoded. These are the low-rate data-jack and SCA-generator shapes, so
 * they are gated directly: every codeword must come back exact on a clean
 * channel, with the AGC locked after acquisition and the FFT window both at
 * the synchronizer's peak and at the CP centre.
 *
 * Configurations (fc 12 kHz, 48 kHz, CP 1/8, QPSK 1/2, 12 codewords):
 *   FFT 256 / 4.8 kHz, FFT 64 / 9.6 kHz, FFT 256 / 2.4 kHz.
 * The uncoded EVM of each is printed alongside, and must be at least as good
 * as the -28 dB the narrow-band work set for the whole FFT x bandwidth grid.
 *
 * Run with:  ./narrowband_test
 * Exits non-zero if any assertion fails.
 */

#include "rf_harness.hpp"

#include <cstdio>

using namespace gw;
using namespace gw_test;

namespace {

int g_passed = 0;
int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) { ++g_passed; std::printf("  [PASS] %s\n", msg); }            \
        else      { ++g_failed; std::printf("  [FAIL] %s\n", msg); }            \
    } while (0)

constexpr double kEvmGateDb = -28.0;

void runConfig(uint16_t fft, float bw) {
    OFDMParams p;
    p.fft_size      = fft;
    p.sample_rate   = 48000;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;
    p.target_bw_hz  = bw;
    p.modulation    = Modulation::QPSK;
    ModemConfig mc;
    mc.sample_rate = 48000;
    mc.center_freq = 12000.f;
    mc.signal_bw   = bw;

    const auto a = computeAllocation(p);
    const auto plan = planConverterFilters(mc, p);
    std::printf("\n  FFT %u / %.0f Hz: %zu data + %zu pilot carriers, occupied "
                "%.0f Hz, cp %zu, converter taps TX %zu / RX %zu\n",
                fft, static_cast<double>(bw), a.dataCount(), a.pilotCount(),
                p.occupiedBandwidthHz(), p.cpLength(), plan.txTaps(),
                plan.rxTaps());

    const size_t n_cw = 12;
    for (size_t early : {size_t(0), p.cpLength() / 2}) {
        float agc = 0.f;
        const double evm = linkEvmDb(p, mc, 30, early,
                                     0x0B0000u + fft + static_cast<uint32_t>(bw),
                                     &agc);
        const Delivery d = deliverCodewords(p, mc, FECRate::Rate_1_2, n_cw,
                                            early, 0.0,
                                            0x0B1000u + fft + static_cast<uint32_t>(bw),
                                            0u);
        char msg[220];
        std::snprintf(msg, sizeof(msg),
                      "FFT %u / %.0f Hz, window %zu early: %zu/%zu QPSK 1/2 "
                      "codewords exact (acquired=%d)",
                      fft, static_cast<double>(bw), early, d.delivered, d.sent,
                      d.acquired ? 1 : 0);
        CHECK(d.acquired && d.sent == n_cw && d.delivered == n_cw, msg);
        std::snprintf(msg, sizeof(msg),
                      "FFT %u / %.0f Hz, window %zu early: uncoded EVM %.1f dB "
                      "<= %.0f dB (AGC locked at %.1f dB)",
                      fft, static_cast<double>(bw), early, evm, kEvmGateDb,
                      static_cast<double>(agc));
        CHECK(evm <= kEvmGateDb, msg);
    }
}

} // namespace

int main() {
    std::printf("=== Narrow-band real-IF decode ===\n");
    runConfig(256, 4800.f);
    runConfig(64, 9600.f);
    runConfig(256, 2400.f);
    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
