/**
 * @file passband_floor_test.cpp
 * @brief Clean-channel implementation floor of the real-IF path.
 *
 * With no noise added, whatever error the receiver sees comes from the
 * modem itself: converter filters, mixer images, the AGC's gain steps, the
 * channel estimator and the window position. The requirement is a
 * floor of -30 dB EVM or better with the AGC running until acquisition and
 * locked after it (which is what the engine does), and requires the highest
 * shipped density to close on it.
 *
 * Gates (fc 12 kHz, 48 kHz, CP 1/8, the FFT window both at the
 * synchronizer's peak — where acquisition leaves it — and at the CP centre,
 * where the fine-timing loop parks it):
 *   1. FFT 256 / 19.2 kHz, 16-QAM: EVM <= -30 dB against the TRANSMITTED
 *      constellation points.
 *   2. FFT 1024 / 19.2 kHz, 256-QAM 5/6: every codeword's payload bytes come
 *      back exact.
 *
 * Measured on this tree (MSVC Release): FFT 256 EVM -35.2 dB at the peak and
 * -50.6 dB at the CP centre (AGC locked at 20.6 dB); FFT 1024 256-QAM 5/6
 * 20/20 codewords at both positions (uncoded EVM -40.3 / -48.6 dB).
 *
 * Run with:  ./passband_floor_test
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

constexpr double kFloorDb = -30.0;

void makeLink(uint16_t fft, Modulation m, OFDMParams& p, ModemConfig& mc) {
    p.fft_size      = fft;
    p.sample_rate   = 48000;
    p.cyclic_prefix = CyclicPrefix::CP_1_8;
    p.target_bw_hz  = 19200.f;
    p.modulation    = m;
    mc.sample_rate  = 48000;
    mc.center_freq  = 12000.f;
    mc.signal_bw    = 19200.f;
}

} // namespace

int main() {
    std::printf("=== Real-IF clean-channel floor (AGC locked after acquisition) ===\n");

    {
        OFDMParams p; ModemConfig mc;
        makeLink(256, Modulation::QAM16, p, mc);
        const size_t cp = p.cpLength();
        for (size_t early : {size_t(0), cp / 2}) {
            float agc = 0.f, snr = 0.f;
            const double evm = linkEvmDb(p, mc, 40, early, 0xF1002u, &agc, &snr);
            char msg[220];
            std::snprintf(msg, sizeof(msg),
                          "FFT 256 / 19.2 kHz 16-QAM, window %zu early: EVM "
                          "%.1f dB <= %.0f dB (AGC locked at %.1f dB, preamble "
                          "SNR estimate %.1f dB)",
                          early, evm, kFloorDb, static_cast<double>(agc),
                          static_cast<double>(snr));
            CHECK(evm <= kFloorDb, msg);
        }
    }
    {
        OFDMParams p; ModemConfig mc;
        makeLink(1024, Modulation::QAM256, p, mc);
        const size_t cp = p.cpLength();
        const size_t n_cw = 20;
        for (size_t early : {size_t(0), cp / 2}) {
            const double evm = linkEvmDb(p, mc, 20, early, 0xF1004u);
            const Delivery d = deliverCodewords(p, mc, FECRate::Rate_5_6, n_cw,
                                                early, 0.0, 0xF1003u, 0u);
            char msg[200];
            std::snprintf(msg, sizeof(msg),
                          "FFT 1024 / 19.2 kHz 256-QAM 5/6, window %zu early: "
                          "%zu/%zu codewords exact (acquired=%d, uncoded EVM "
                          "%.1f dB)", early, d.delivered, d.sent,
                          d.acquired ? 1 : 0, evm);
            CHECK(d.acquired && d.delivered == d.sent && d.sent == n_cw, msg);
        }
    }

    std::printf("\n=== Results: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
