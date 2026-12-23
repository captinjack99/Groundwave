/**
 * @file scorecard.cpp
 * @brief Throughput + link-budget table generator for the Groundwave vs HD Radio
 *        comparison. For each modcod it prints the modem's OWN required Es/N0
 *        (computeThreshold, held within [-1, +2] dB of the measured AWGN closing by
 *        benchmark_waterfall --awgn-gate; currently within 0.5 dB) and the
 *        net info bitrate delivered when the OFDM signal occupies each scenario
 *        bandwidth (carrierNetBitrate of the link built on that numerology: the
 *        mode table's outer code, preambles, auto guard bands, default
 *        pilots/CP).
 *
 * Scenario B: ~36 kHz SCA baseband (rides alongside analog FM).
 * Scenario C: ~140 kHz = the RF footprint hybrid IBOC's digital sidebands use.
 *
 * Occupied bandwidth is modeled as the complex-baseband sample rate, so net
 * bitrate already accounts for guard bands, pilots, CP, FEC, outer code,
 * codeword headers, and preambles.
 */
#include "carrier_link.hpp"
#include "snr_calculator.hpp"
#include "types.hpp"

#include <cstdio>
#include <cstring>

using namespace gw;

namespace {
struct MC { Modulation m; FECRate f; const char* name; };

float netKbps(Modulation m, FECRate fec, uint32_t occupied_bw_hz) {
    OFDMParams o;
    o.fft_size      = 1024;
    o.sample_rate   = occupied_bw_hz;   // occupied BW ~= complex baseband rate
    o.modulation    = m;
    o.pilot_spacing = 8;
    o.cyclic_prefix = CyclicPrefix::CP_1_8;
    o.dc_null       = true;
    o.target_bw_hz  = 0.f;              // auto guard (~5%/side)
    const int mode = linkModeFor(m, fec);
    if (mode < 0) return 0.f;
    const CarrierLinkConfig cfg =
        makeCarrierLinkConfig(o, CarrierModes{{static_cast<uint8_t>(mode)}});
    return static_cast<float>(carrierNetBitrate(cfg, static_cast<uint8_t>(mode)) / 1000.0);
}
} // namespace

int main(int argc, char** argv) {
    // The table has no options; say so rather than ignoring what was typed.
    if (argc > 1) {
        const bool help = !std::strcmp(argv[1], "-h") || !std::strcmp(argv[1], "--help");
        if (!help) std::fprintf(stderr, "Error: unknown option '%s'.\n", argv[1]);
        std::fprintf(stderr, "scorecard (no options): prints the modcod "
                             "throughput and link-budget table.\n");
        return help ? 0 : 2;
    }

    const MC ladder[] = {
        {Modulation::BPSK,   FECRate::Rate_1_2, "BPSK   1/2"},
        {Modulation::QPSK,   FECRate::Rate_1_2, "QPSK   1/2"},
        {Modulation::QPSK,   FECRate::Rate_3_4, "QPSK   3/4"},
        {Modulation::QAM16,  FECRate::Rate_1_2, "16-QAM 1/2"},
        {Modulation::QAM16,  FECRate::Rate_3_4, "16-QAM 3/4"},
        {Modulation::QAM64,  FECRate::Rate_2_3, "64-QAM 2/3"},
        {Modulation::QAM64,  FECRate::Rate_5_6, "64-QAM 5/6"},
        {Modulation::QAM256, FECRate::Rate_3_4, "256QAM 3/4"},
    };

    std::printf("=== Groundwave modcod ladder: required SNR + net throughput ===\n");
    std::printf("(net kbps = the link's net rate, auto guards, pilot/8, CP 1/8)\n\n");
    std::printf("  modcod     | reqEs/N0 | bits/Hz | SCA 36 kHz | IBOC-fp 140 kHz\n");
    std::printf("  -----------+----------+---------+------------+----------------\n");
    for (const auto& mc : ladder) {
        ModCodThreshold t = computeThreshold(mc.m, mc.f);
        float sca  = netKbps(mc.m, mc.f, 36000);
        float iboc = netKbps(mc.m, mc.f, 140000);
        float bits_per_hz = iboc * 1000.f / 140000.f;   // net bits/Hz
        std::printf("  %-10s | %6.1f dB | %6.2f  | %7.1f kb | %9.1f kb\n",
                    mc.name, t.threshold_db, bits_per_hz, sca, iboc);
    }
    std::printf("\nReference (published, approx): hybrid IBOC delivers ~96 kbps "
                "(HD1, MP1) up to ~150 kbps (extended modes) in ~140 kHz of\n"
                "flanking digital sidebands -> ~0.7-1.1 net bits/Hz, fixed "
                "QPSK-class robustness, HDC codec, convolutional FEC.\n");
    return 0;
}
