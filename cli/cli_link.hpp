/**
 * @file cli_link.hpp
 * @brief What the three command-line tools share: option tokens, the mode
 *        table lookup, and the carrier configuration.
 *
 * gw_encode, gw_decode and gw_modem all send and receive through
 * gw::CarrierTx / gw::CarrierRx, so a signal made by one is decodable by any
 * other with the same -m, -f, -F, -s, -c and --bw. The configuration is built
 * in one place, here, so the three cannot drift apart.
 *
 * -m and -f name the link mode the carrier is planned for (the one mode its
 * frame length, preamble, and PLS copies are built for; linkFrameProfileFor)
 * and the mode the transmitter sends in. The receiver reads the mode of each frame from the
 * frame's PLS.
 */
#pragma once

#include "types.hpp"
#include "ldpc.hpp"
#include "link_frame.hpp"
#include "carrier_link.hpp"
#include "config_json.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace gw {
namespace cli {

/// Frame length target and preamble interval of every command-line carrier.
inline constexpr double kFrameTargetS      = 0.100;
inline constexpr double kPreambleIntervalS = 1.0;

/// Per-packet cost in the container: 2 header bytes and the CRC-16.
inline constexpr size_t kPacketOverheadBytes = 2 + kLinkPacketCrcBytes;

inline Modulation parseMod(const std::string& s, bool& ok) {
    ok = true;
    if (s == "bpsk") return Modulation::BPSK;
    if (s == "qpsk") return Modulation::QPSK;
    if (s == "qam16") return Modulation::QAM16;
    if (s == "qam64") return Modulation::QAM64;
    if (s == "qam256") return Modulation::QAM256;
    if (s == "qam1024") return Modulation::QAM1024;
    if (s == "qam4096") return Modulation::QAM4096;
    ok = false;
    return Modulation::QPSK;
}

inline FECRate parseFec(const std::string& s, bool& ok) {
    ok = true;
    if (s == "1/4")  return FECRate::Rate_1_4;
    if (s == "1/3")  return FECRate::Rate_1_3;
    if (s == "2/5")  return FECRate::Rate_2_5;
    if (s == "1/2")  return FECRate::Rate_1_2;
    if (s == "3/5")  return FECRate::Rate_3_5;
    if (s == "2/3")  return FECRate::Rate_2_3;
    if (s == "3/4")  return FECRate::Rate_3_4;
    if (s == "4/5")  return FECRate::Rate_4_5;
    if (s == "5/6")  return FECRate::Rate_5_6;
    if (s == "8/9")  return FECRate::Rate_8_9;
    if (s == "9/10") return FECRate::Rate_9_10;
    ok = false;
    return FECRate::Rate_1_2;
}

inline const char* modToken(Modulation m) {
    switch (m) {
        case Modulation::BPSK:    return "bpsk";
        case Modulation::QPSK:    return "qpsk";
        case Modulation::QAM16:   return "qam16";
        case Modulation::QAM64:   return "qam64";
        case Modulation::QAM256:  return "qam256";
        case Modulation::QAM1024: return "qam1024";
        case Modulation::QAM4096: return "qam4096";
        default:                  return "?";
    }
}

inline const char* fecToken(FECRate r) {
    switch (r) {
        case FECRate::Rate_1_4:  return "1/4";
        case FECRate::Rate_1_3:  return "1/3";
        case FECRate::Rate_2_5:  return "2/5";
        case FECRate::Rate_1_2:  return "1/2";
        case FECRate::Rate_3_5:  return "3/5";
        case FECRate::Rate_2_3:  return "2/3";
        case FECRate::Rate_3_4:  return "3/4";
        case FECRate::Rate_4_5:  return "4/5";
        case FECRate::Rate_5_6:  return "5/6";
        case FECRate::Rate_8_9:  return "8/9";
        case FECRate::Rate_9_10: return "9/10";
        default:                 return "?";
    }
}

/** Mode-table index for -m/-f, or -1. A mode is accepted when the table has it
 *  with no repetition: the Protograph standard run first, then the LowRate
 *  codes (BPSK and QPSK at 1/4 and 1/3). */
inline int cliLinkMode(Modulation mod, FECRate rate) {
    return linkModeFor(mod, rate);
}

/** "bpsk 1/2, bpsk 3/5, ..." for every pair cliLinkMode accepts. */
inline std::string cliLinkModeList() {
    std::string s;
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const LinkMode* m = linkMode(static_cast<uint8_t>(i));
        if (!m || m->repeat != 1) continue;
        if (cliLinkMode(m->mod, m->rate) != static_cast<int>(i)) continue;
        if (!s.empty()) s += ", ";
        s += modToken(m->mod);
        s += ' ';
        s += fecToken(m->rate);
    }
    return s;
}

/** Mode index for -m/-f, or -1 after printing the refusal with the list. */
inline int requireCliLinkMode(Modulation mod, FECRate rate) {
    const int idx = cliLinkMode(mod, rate);
    if (idx < 0)
        std::fprintf(stderr,
            "Error: %s %s is not in the link mode table.\n"
            "       Modes the tools accept: %s\n",
            modToken(mod), fecToken(rate), cliLinkModeList().c_str());
    return idx;
}

/** The carrier every tool runs: frames of about kFrameTargetS, a preamble
 *  every kPreambleIntervalS, transmitting `mode`. The frame shape comes from
 *  the modes the carrier declares: `declared_modes` when a plan names them,
 *  else `mode` alone, which is what -m and -f state. Throws
 *  std::invalid_argument (a sentence a user can act on) when `ofdm` and the
 *  modes cannot make a carrier. `frame` carries a pinned frame shape
 *  (profile_long_syms, profile_symbols) the way a plan's carrier does: 0 derives
 *  it, a nonzero value is held against what the modes need and refused when
 *  below it (frameProfileOfPlan). Both ends of a link must carry the same. */
inline CarrierLinkConfig makeCliLinkConfig(const OFDMParams& ofdm, int mode,
                                           bool use_mmse,
                                           const std::vector<uint8_t>& declared_modes = {},
                                           const FrameParams& frame = FrameParams{}) {
    std::vector<uint8_t> declared = declared_modes;
    declared.push_back(static_cast<uint8_t>(mode));
    CarrierLinkConfig cfg = makeCarrierLinkConfig(
        ofdm, frameProfileOfPlan(ofdm, declared, frame, kFrameTargetS), kPreambleIntervalS);
    cfg.tx_mode  = static_cast<uint8_t>(mode);
    cfg.use_mmse = use_mmse;
    return cfg;
}

/** Opus bitrate for a link that carries `net_bps`: one 20 ms CBR packet plus
 *  its header and CRC per 20 ms with a byte to spare, never above 24 kbps.
 *  May come out below Opus's 6000 bps minimum; the caller refuses that. */
inline uint32_t fitOpusBps(double net_bps) {
    const double room = std::floor(net_bps * 0.020 / 8.0) -
                        static_cast<double>(kPacketOverheadBytes) - 1.0;
    const double fitted = std::max(0.0, room) * 8.0 / 0.020;
    return fitted < 24000.0 ? static_cast<uint32_t>(fitted) : 24000u;
}

} // namespace cli
} // namespace gw
