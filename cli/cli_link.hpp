/**
 * @file cli_link.hpp
 * @brief What the three command-line tools share: option tokens, the mode
 *        table lookup, and the carrier configuration.
 *
 * gw_encode, gw_decode and gw_modem all send and receive through
 * gw::CarrierTx / gw::CarrierRx on the stream air interface, so a signal made
 * by one is decodable by any other with the same -F, -s, -c and --bw and the
 * same preamble length. The configuration is built in one place, here
 * (makeCliStreamConfig), so the three cannot drift apart.
 *
 * -m and -f name the mode the transmitter sends in. The frame's length follows
 * from the plan alone. The preamble's length follows from the declared modes
 * (-m/-f, --declare, --plan), or is pinned with --long-syms. The receiver reads
 * the mode from the pilots.
 */
#pragma once

#include "types.hpp"
#include "ldpc.hpp"
#include "link_modes.hpp"
#include "carrier_link.hpp"
#include "config_json.hpp"
#include "snr_calculator.hpp"   // modulationName / fecRateName

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace gw {
namespace cli {

/// Per-packet cost in the container: 2 header bytes and the CRC-16.
inline constexpr size_t kPacketOverheadBytes = 2 + kLinkPacketCrcBytes;

// ---------------------------------------------------------------------------
// Numeric option values
//
// One strict reader for every numeric option of the three tools. The whole
// argument must be the number: digits only, with one decimal point where the
// option is fractional, and a leading minus only where the option takes
// negative values. A plus sign, a leading or trailing space, an exponent, a
// hexadecimal form, "nan" and "inf", and anything after the digits are
// refused, and so is a value outside the option's range. (strtoul reads
// "-4294967040" as 256 and skips leading spaces; none of that is wanted.)
// ---------------------------------------------------------------------------

/// A whole number: digits, with a leading '-' only when `lo` is negative.
/// False when the text is not exactly that or the value is outside [lo, hi].
inline bool parseWhole(const std::string& s, long long lo, long long hi, long long& out) {
    size_t i = 0;
    bool neg = false;
    if (i < s.size() && s[i] == '-') {
        if (lo >= 0) return false;
        neg = true;
        ++i;
    }
    if (i == s.size()) return false;
    long long v = 0;
    for (; i < s.size(); ++i) {
        const int d = s[i] - '0';
        if (d < 0 || d > 9) return false;
        if (v > (std::numeric_limits<long long>::max() - d) / 10) return false;
        v = v * 10 + d;
    }
    if (neg) v = -v;
    if (v < lo || v > hi) return false;
    out = v;
    return true;
}

/// A decimal number: digits, optionally a '.' and more digits, and a leading
/// '-' only when `lo` is negative. A value at or below `lo` is refused when
/// `lo_open`. False when the text is not exactly that or is outside the range.
inline bool parseDecimal(const std::string& s, double lo, bool lo_open, double hi, double& out) {
    size_t i = 0;
    if (i < s.size() && s[i] == '-') {
        if (lo >= 0.0) return false;
        ++i;
    }
    size_t int_digits = 0;
    while (i < s.size() && s[i] >= '0' && s[i] <= '9') { ++i; ++int_digits; }
    if (int_digits == 0) return false;
    if (i < s.size() && s[i] == '.') {
        ++i;
        size_t frac_digits = 0;
        while (i < s.size() && s[i] >= '0' && s[i] <= '9') { ++i; ++frac_digits; }
        if (frac_digits == 0) return false;
    }
    if (i != s.size()) return false;
    const double v = std::strtod(s.c_str(), nullptr);
    if (!std::isfinite(v) || v > hi || v < lo || (lo_open && v <= lo)) return false;
    out = v;
    return true;
}

inline std::string wholeRangeText(long long lo, long long hi) {
    return "a whole number from " + std::to_string(lo) + " to " + std::to_string(hi) +
           ", digits only";
}

inline std::string decimalRangeText(double lo, bool lo_open, double hi) {
    char b[64];
    std::string t = "a number, digits with an optional decimal point, ";
    std::snprintf(b, sizeof(b), "%.10g", lo);
    t += lo_open ? std::string("greater than ") + b : std::string("at least ") + b;
    if (hi < 1e30) {
        std::snprintf(b, sizeof(b), "%.10g", hi);
        t += std::string(" and at most ") + b;
    }
    return t;
}

inline std::string badValueText(const std::string& opt, const std::string& v,
                                const std::string& want) {
    return "'" + v + "' is not a valid value for " + opt + " (" + want + ").";
}

/// Read option `opt`'s whole-number value into `out`; on failure `err` holds
/// the sentence that names the option and the range.
inline bool takeWhole(const std::string& opt, const std::string& v, long long lo, long long hi,
                      long long& out, std::string& err) {
    if (parseWhole(v, lo, hi, out)) return true;
    err = badValueText(opt, v, wholeRangeText(lo, hi));
    return false;
}

inline bool takeU32(const std::string& opt, const std::string& v, uint32_t& out,
                    std::string& err) {
    long long x = 0;
    if (!takeWhole(opt, v, 0, 4294967295LL, x, err)) return false;
    out = static_cast<uint32_t>(x);
    return true;
}

inline bool takeInt(const std::string& opt, const std::string& v, int lo, int& out,
                    std::string& err) {
    long long x = 0;
    if (!takeWhole(opt, v, lo, 2147483647LL, x, err)) return false;
    out = static_cast<int>(x);
    return true;
}

/// A fractional option into a float; `lo_open` makes `lo` itself invalid.
inline bool takeFloat(const std::string& opt, const std::string& v, double lo, bool lo_open,
                      double hi, float& out, std::string& err) {
    double d = 0.0;
    if (!parseDecimal(v, lo, lo_open, hi, d)) {
        err = badValueText(opt, v, decimalRangeText(lo, lo_open, hi));
        return false;
    }
    out = static_cast<float>(d);
    return true;
}

inline constexpr double kFloatMax = 3.0e38;   // below the float limit, so the cast stays finite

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

/** The carrier every tool runs, on the stream air interface, transmitting
 *  `mode`. The declared modes are `declared_modes` and `mode`. They set the
 *  preamble's long symbols unless `frame` pins them (profile_long_syms, held
 *  against what the modes need by preambleLongSymsOfPlan). Throws
 *  std::invalid_argument (a sentence a user can act on) when `ofdm` and the
 *  modes cannot make a carrier. Both ends of a link must arrive at the same
 *  preamble length. */
inline CarrierLinkConfig makeCliStreamConfig(const OFDMParams& ofdm, int mode,
                                             bool use_mmse,
                                             const std::vector<uint8_t>& declared_modes = {},
                                             const FrameParams& frame = FrameParams{}) {
    CarrierModes modes;
    modes.preambles = frame.preambles;   // what is transmitted; a receiver finds out
    modes.declared = declared_modes;
    modes.declared.push_back(static_cast<uint8_t>(mode));
    if (frame.profile_long_syms != 0)
        modes.preamble_long_syms =
            static_cast<uint8_t>(preambleLongSymsOfPlan(ofdm, modes.declared, frame));
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdm, modes);
    cfg.tx_mode  = static_cast<uint8_t>(mode);
    cfg.use_mmse = use_mmse;
    return cfg;
}

/** Silence a tool puts after the last frame of a file: one OFDM symbol, so the
 *  receiver has samples past the end of that frame. */
inline size_t cliTailSamples(const CarrierLinkConfig& cfg) { return cfg.ofdm.symbolLength(); }

/** The low-pass of the down-converter that reads a passband file: its length,
 *  and its cut-off as a share of the occupied bandwidth. The cut-off stands
 *  outside the band's edge (half the bandwidth), so the outer carriers come
 *  through flat: with 65 taps cut at the edge, a clean 1024-QAM file of a
 *  2400 Hz carrier lost codewords. */
inline constexpr size_t kCliDownTaps   = 129;
inline constexpr float  kCliDownCutoff = 0.6f;

/** What a tool is told about the preamble of its carrier, beyond -m and -f: a
 *  pinned length and the other modes the far end declares. A GUI carrier that
 *  pins its preamble or declares more modes can have a longer preamble than one
 *  mode alone gives, and a tool end states the same. */
struct FrameOptions {
    FrameParams frame;                 ///< profile_long_syms, preambles
    std::vector<uint8_t> declared;     ///< modes declared besides -m/-f
    std::string plan_path;             ///< --plan
    unsigned pilot_spacing = 0;        ///< --pilot-spacing; 0 = the default
    unsigned plan_carrier = 1;         ///< --carrier
    bool long_syms_given = false;
    bool preambles_given = false;
    bool mod_given = false;            ///< -m on the line
    bool fec_given = false;            ///< -f on the line
    bool has_plan_mode = false;        ///< set by resolveFrameOptions
    Modulation plan_mod = Modulation::QPSK;
    FECRate plan_fec = FECRate::Rate_1_2;
    std::string layers;                ///< --layers, as written
    FECRate strong = FECRate::Rate_1_2, weak = FECRate::Rate_1_2;
    int alpha = 0;                     ///< --alpha; 0 = not given
    uint8_t layered_mode = 0;          ///< set by resolveFrameOptions; 0 = one layer
    std::vector<std::string> plan_notes;   ///< what the loader said about the plan file, for the tool to print
};

inline bool isFrameOption(const std::string& a) {
    return a == "--long-syms" || a == "--frame-symbols" || a == "--declare" ||
           a == "--plan" || a == "--carrier" || a == "--layers" || a == "--alpha" ||
           a == "--pilot-spacing" || a == "--preambles";
}

/** One "mod:rate" token ("qpsk:1/2") into a mode index; false with `err` set. */
inline bool parseDeclaredMode(const std::string& tok, uint8_t& out, std::string& err) {
    const size_t c = tok.find(':');
    bool ok_m = false, ok_f = false;
    Modulation m = Modulation::QPSK;
    FECRate f = FECRate::Rate_1_2;
    if (c != std::string::npos) {
        m = parseMod(tok.substr(0, c), ok_m);
        f = parseFec(tok.substr(c + 1), ok_f);
    }
    const int idx = (ok_m && ok_f) ? cliLinkMode(m, f) : -1;
    if (idx < 0) {
        err = "'" + tok + "' is not a mode written as modulation:rate (for example "
              "qpsk:1/2) that the link mode table has; the table: " + cliLinkModeList();
        return false;
    }
    out = static_cast<uint8_t>(idx);
    return true;
}

/** Take the option `a` with value `v` into `fo`. False with `err` set when the
 *  value is not valid. */
inline bool parseFrameOption(const std::string& a, const std::string& v, FrameOptions& fo,
                             std::string& err) {
    const auto whole = [&](long long lo, long long hi, long long& out) {
        return takeWhole(a, v, lo, hi, out, err);
    };
    long long x = 0;
    if (a == "--long-syms") {
        if (!whole(2, 16, x)) return false;
        fo.frame.profile_long_syms = static_cast<uint8_t>(x);
        fo.long_syms_given = true;
    } else if (a == "--frame-symbols") {
        err = "--frame-symbols is no longer a setting: the frame length is fixed by the "
              "format. Remove it.";
        return false;
    } else if (a == "--pilot-spacing") {
        if (!whole(2, 32, x)) return false;
        fo.pilot_spacing = static_cast<unsigned>(x);
    } else if (a == "--carrier") {
        if (!whole(1, 2, x)) return false;
        fo.plan_carrier = static_cast<unsigned>(x);
    } else if (a == "--plan") {
        fo.plan_path = v;
    } else if (a == "--preambles") {
        fo.preambles_given = true;
        if (!detail::strToPreamblesChecked(v, fo.frame.preambles)) {
            err = "'" + v + "' is not a valid value for --preambles (beacon, cadence, or none).";
            return false;
        }
    } else if (a == "--layers") {
        const size_t plus = v.find('+');
        bool ok_s = false, ok_w = false;
        if (plus != std::string::npos) {
            fo.strong = parseFec(v.substr(0, plus), ok_s);
            fo.weak = parseFec(v.substr(plus + 1), ok_w);
        }
        if (!ok_s || !ok_w) {
            err = "'" + v + "' is not a valid value for --layers (the code rates of the strong "
                  "and the weak layer, for example 2/3+1/2).";
            return false;
        }
        fo.layers = v;
    } else if (a == "--alpha") {
        if (!whole(1, 2, x)) return false;
        fo.alpha = static_cast<int>(x);
    } else if (a == "--declare") {
        std::stringstream ss(v);
        std::string tok;
        while (std::getline(ss, tok, ',')) {
            uint8_t m = 0;
            if (!parseDeclaredMode(tok, m, err)) return false;
            fo.declared.push_back(m);
        }
    }
    return true;
}

/** After every option is read: with --plan, take the preamble length pinned in
 *  that file's carrier entry (--long-syms given on the line wins)
 *  and add the carrier's own mode to the declared modes. The file is read with
 *  the configuration reader, so a pin means what it means in the GUI. A file
 *  holds one mode per carrier: state further modes with --declare. False with `err` set when the file or its carrier cannot be used. */
inline bool resolveFrameOptions(FrameOptions& fo, std::string& err) {
    if (!fo.layers.empty()) {
        if (fo.mod_given || fo.fec_given) {
            err = "--layers takes the place of -m and -f: give one or the other.";
            return false;
        }
        const int alpha = fo.alpha != 0 ? fo.alpha : 2;
        const int m = linkModeForLayers(fo.strong, fo.weak, alpha);
        if (m < 0) {
            err = "the link mode table has no layered mode " + fo.layers + " with ratio " +
                  std::to_string(alpha) + ".";
            return false;
        }
        fo.layered_mode = static_cast<uint8_t>(m);
    } else if (fo.alpha != 0) {
        err = "--alpha goes with --layers.";
        return false;
    }
    if (fo.plan_path.empty()) return true;
    std::ifstream in(fo.plan_path, std::ios::binary);
    if (!in) {
        err = "cannot read the plan file '" + fo.plan_path + "'.";
        return false;
    }
    std::stringstream buf;
    buf << in.rdbuf();
    AppState st;
    std::string refusal;
    if (!loadConfigDocument(buf.str(), st, fo.plan_notes, refusal)) {
        err = refusal;
        return false;
    }
    if (fo.plan_carrier == 2 && !st.carrier2.enabled) {
        err = "the plan file lists no carrier 2.";
        return false;
    }
    const OFDMParams& o = fo.plan_carrier == 2 ? st.carrier2.ofdm : st.ofdm;
    const FrameParams& f = fo.plan_carrier == 2 ? st.carrier2.frame : st.frame;
    if (!fo.long_syms_given) fo.frame.profile_long_syms = f.profile_long_syms;
    if (!fo.preambles_given) fo.frame.preambles = f.preambles;
    const int m = linkModeOf(o, f);
    if (m < 0) {
        err = std::string("the plan file's carrier uses ") + modToken(o.modulation) + " " +
              fecToken(f.fec_rate) + ", which is not a mode of this air interface. Choose "
              "another pair in the file. The modes: " + cliLinkModeList();
        return false;
    }
    fo.declared.push_back(static_cast<uint8_t>(m));
    fo.has_plan_mode = true;
    if (f.layered_mode != 0 && fo.layers.empty() && !fo.mod_given && !fo.fec_given)
        fo.layered_mode = static_cast<uint8_t>(m);
    fo.plan_mod = o.modulation;
    fo.plan_fec = f.fec_rate;
    return true;
}

/** The mode a tool runs: the plan file's, where -m or -f does not say. */
inline void applyPlanMode(const FrameOptions& fo, Modulation& mod, FECRate& fec) {
    if (!fo.has_plan_mode) return;
    if (!fo.mod_given) mod = fo.plan_mod;
    if (!fo.fec_given) fec = fo.plan_fec;
}

/** The mode a tool runs: the layered one when there is one, otherwise the pair
 *  -m and -f name; -1 after printing the refusal. */
inline int requireToolMode(const FrameOptions& fo, Modulation mod, FECRate rate) {
    return fo.layered_mode != 0 ? static_cast<int>(fo.layered_mode) : requireCliLinkMode(mod, rate);
}

/** "QPSK 1/2", or the layered mode's name. */
inline std::string toolModeName(const FrameOptions& fo, Modulation mod, FECRate rate) {
    if (fo.layered_mode != 0) return linkModeName(fo.layered_mode);
    return std::string(modulationName(mod)) + " " + fecRateName(rate);
}

/** The option lines the three tools add to their usage text. */
inline const char* frameOptionUsage() {
    return
        "  --layers s+w: send a layered mode in place of -m/-f: the code rates of the\n"
        "      strong and the weak layer, for example 2/3+1/2. A receiver needs it only\n"
        "      where the preamble's length depends on it\n"
        "  --alpha 1|2: the layer ratio with --layers (default 2)\n"
        "  --long-syms N: pin the preamble's long symbols (2 to 16); absent derives them\n"
        "      from the declared modes\n"
        "  --declare m:r,m:r: modes the far end declares besides -m/-f, each as\n"
        "      modulation:rate, for example qpsk:1/2,bpsk:1/4\n"
        "  --plan file [--carrier N]: take carrier N's (default 1) pinned preamble,\n"
        "      preambles sent, and mode from a configuration file; --long-syms,\n"
        "      --preambles, -m, and -f on the line win over it. Nothing else is read\n"
        "      from the file: give -F, -s, -c, and, where the carrier's pilots are not\n"
        "      8 apart, --pilot-spacing on the line\n"
        "  The declared modes and the pin set the preamble's length, which both ends\n"
        "  must share. The frame's length follows from the plan.\n";
}

/** The option line the two tools that transmit add to their usage text. */
inline const char* preambleOptionUsage() {
    return
        "  --preambles beacon|cadence|none: what the transmitter sends between the\n"
        "      frames: one preamble per superframe (default), one about every second,\n"
        "      or none. A transmission starts with one whatever is set. The receiver\n"
        "      needs no setting. With none, a receiver run with --no-pilot-search finds\n"
        "      the station only from its start\n";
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
