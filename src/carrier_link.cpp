/**
 * @file carrier_link.cpp
 * @brief Configuration helpers and CarrierLink of carrier_link.hpp.
 *        CarrierTx is in carrier_tx.cpp, CarrierRx in carrier_rx.cpp.
 */
#include "carrier_link.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

namespace gw {

namespace {

// Empty when the frame fits kCarrierMaxFrameSeconds; otherwise the sentence.
std::string frameTooLong(const CarrierLinkConfig& cfg, size_t data_carriers) {
    const double frame_s = static_cast<double>(carrierFrameSamples(cfg)) /
                           static_cast<double>(cfg.ofdm.sample_rate ? cfg.ofdm.sample_rate : 48000u);
    if (frame_s <= kCarrierMaxFrameSeconds) return {};
    char b[64];
    std::snprintf(b, sizeof b, "%.1f s", frame_s);
    return std::string("The frame lasts ") + b + ", longer than the " +
           std::to_string(static_cast<int>(kCarrierMaxFrameSeconds)) +
           " s a receiver can hold: the carrier has " + std::to_string(data_carriers) +
           " data carriers, too few for a frame of that mode. Widen the carrier, "
           "or choose a less robust most-robust mode.";
}

std::string fmtHz(double hz) {
    char b[48];
    std::snprintf(b, sizeof b, "%.6g Hz", hz);
    return b;
}

std::string tooNarrowForPreamble(size_t data_carriers) {
    return "The carrier has " + std::to_string(data_carriers) +
           " data carriers, too few for a preamble the receiver can acquire (16 long symbols "
           "give at most " + std::to_string(16 * data_carriers) + "). Widen the carrier.";
}

std::string pilotRefusal(const std::string& why) {
    return "The pilots of this carrier cannot carry the stream air interface: " + why +
           ". Change the pilot spacing, the FFT size, the sample rate, or the carrier runs.";
}

std::string differs(const char* what, unsigned long long have, unsigned long long rule) {
    return std::string("The configuration's ") + what + " is " + std::to_string(have) +
           " but the rule gives " + std::to_string(rule) +
           ": rebuild the configuration with makeCarrierLinkConfig.";
}

// What the shortest attempt to tune in holds: its frames, from the first one
// after a preamble, and the preambles among them.
std::string tuneInHoldProblem(const OFDMParams& o, size_t frame_symbols, uint32_t preamble_every_frames,
                              unsigned long_syms) {
    const size_t sym = o.symbolLength();
    const size_t frame = frame_symbols * sym;
    const size_t preambles = (kAirAcquireMinFrames - 1) / preamble_every_frames;
    const size_t held = kAirAcquireMinFrames * frame +
        preambles * (static_cast<size_t>(kAirPreambleShortSymbols) + long_syms) * sym;
    if (held <= kAirHoldMaxBytes / sizeof(ComplexSample)) return {};
    const double rate = static_cast<double>(o.sample_rate ? o.sample_rate : 48000u);
    char text[240];
    std::snprintf(text, sizeof text,
                  "A receiver could not tune in: it needs %u frames, %.0f s of samples at %.0f kHz, more than "
                  "it can hold. Lower the carrier's sample rate, widen the carrier, or use a smaller FFT.",
                  static_cast<unsigned>(kAirAcquireMinFrames), static_cast<double>(held) / rate, rate / 1000.0);
    return text;
}

// Every derived field of cfg.air and the copies of it in the older fields,
// against the rules. Empty when they all agree.
std::string airFieldProblem(const CarrierLinkConfig& cfg, const SubcarrierAllocation& alloc) {
    const CarrierAir& a = cfg.air;
    const AirPlan plan = airPlanFromOfdm(cfg.ofdm);
    if (a.plan.fft_size != plan.fft_size) return differs("plan FFT size", a.plan.fft_size, plan.fft_size);
    if (a.plan.cp_samples != plan.cp_samples)
        return differs("plan cyclic prefix in samples", a.plan.cp_samples, plan.cp_samples);
    if (a.plan.sample_rate != plan.sample_rate)
        return differs("plan sample rate", a.plan.sample_rate, plan.sample_rate);
    if (a.plan.data_cells != plan.data_cells)
        return differs("plan data cells a symbol", a.plan.data_cells, plan.data_cells);

    const AirFrame frame = airFrame(plan);
    if (!frame.ok) return frame.reason;
    if (!a.frame.ok || !a.frame.reason.empty())
        return "The configuration's frame is marked as refused: rebuild the configuration with "
               "makeCarrierLinkConfig.";
    if (a.frame.symbols != frame.symbols)
        return differs("frame length in symbols", a.frame.symbols, frame.symbols);
    if (a.frame.cells_per_frame != frame.cells_per_frame)
        return differs("cells a frame", a.frame.cells_per_frame, frame.cells_per_frame);
    if (a.frame.frame_samples != frame.frame_samples)
        return differs("samples a frame", a.frame.frame_samples, frame.frame_samples);
    if (a.frame.superframe_cells != frame.superframe_cells)
        return differs("cells a superframe", a.frame.superframe_cells, frame.superframe_cells);
    if (a.frame.superframe_samples != frame.superframe_samples)
        return differs("samples a superframe", a.frame.superframe_samples, frame.superframe_samples);

    if (a.preamble_long_syms != cfg.frame.preamble_long_syms)
        return "The configuration's two counts of preamble long symbols differ (" +
               std::to_string(a.preamble_long_syms) + " and " +
               std::to_string(cfg.frame.preamble_long_syms) +
               "): rebuild the configuration with makeCarrierLinkConfig.";
    const AirPreamble pre = airPreamble(plan, a.preamble_long_syms);
    if (!pre.ok) return pre.reason;
    if (a.preamble_every_frames != pre.P_pre)
        return differs("preamble interval in frames", a.preamble_every_frames, pre.P_pre);
    if (cfg.preamble_every_frames != pre.P_pre)
        return differs("copy of the preamble interval in frames", cfg.preamble_every_frames, pre.P_pre);
    if (cfg.frame.symbols_per_frame != frame.symbols)
        return differs("copy of the frame length in symbols", cfg.frame.symbols_per_frame, frame.symbols);
    if (cfg.frame.interleaver_seed != a.interleaver_seed)
        return differs("copy of the interleaver seed", cfg.frame.interleaver_seed, a.interleaver_seed);

    if (!a.pilots)
        return "The configuration has no pilot plan: build it with makeCarrierLinkConfig.";
    const AirPilotPlan& q = *a.pilots;
    // airPilotGroups marks the steady pilots -1; the rest share the word groups.
    std::vector<int> group;
    airPilotGroups(alloc, 1, group);
    size_t carrying = 0;
    for (const int g : group)
        if (g >= 0) ++carrying;
    const size_t S = static_cast<size_t>(frame.symbols);
    const size_t G = airWordGroups(S, carrying);
    const AirPlanIdentity id = airPlanIdentity(cfg.ofdm, alloc, S, G, a.interleaver_seed);
    if (q.identity.h != id.h || q.identity.c != id.c)
        return "The pilot plan belongs to another carrier setup or interleaver seed: rebuild the "
               "configuration with makeCarrierLinkConfig.";
    if (q.symbols != S) return differs("pilot plan's frame length in symbols", q.symbols, S);
    if (q.groups != G) return differs("pilot plan's word group count", q.groups, G);
    const size_t P = alloc.pilotCount();
    if (q.pilots != P) return differs("pilot plan's pilot count", q.pilots, P);
    if (q.data_cells != alloc.dataCount())
        return differs("pilot plan's data cells a symbol", q.data_cells, alloc.dataCount());
    if (q.p.size() != S * P || q.family.r.size() != kPilotSuperframeFrames * P ||
        q.signature.size() != kPilotSuperframeFrames * P || q.group.size() != P || q.stream_bin.size() != P)
        return "The pilot plan's sign tables do not have the size of this carrier: rebuild the "
               "configuration with makeCarrierLinkConfig.";
    return {};
}

}  // namespace

size_t carrierPreambleShortSamples(const CarrierLinkConfig& cfg) {
    if (cfg.air.on) return kAirPreambleShortSymbols * cfg.ofdm.symbolLength();
    return kCarrierShortReps * (static_cast<size_t>(cfg.ofdm.fft_size) / 4);
}

size_t carrierPreambleSamples(const CarrierLinkConfig& cfg) {
    if (cfg.air.on)
        return carrierPreambleShortSamples(cfg) +
               static_cast<size_t>(cfg.frame.preamble_long_syms) * cfg.ofdm.symbolLength();
    return kCarrierShortReps * (static_cast<size_t>(cfg.ofdm.fft_size) / 4) +
           static_cast<size_t>(cfg.frame.preamble_long_syms) * cfg.ofdm.symbolLength();
}

size_t carrierFrameSamples(const CarrierLinkConfig& cfg) {
    return cfg.frame.symbols_per_frame * cfg.ofdm.symbolLength();
}

namespace {

// The configuration for an already chosen frame shape. `who` names what the
// frame was sized for in a refusal ("mode 8", "the declared modes");
// `fallback_tx_mode` is the mode the transmitter starts in when the default
// does not fit the frame.
CarrierLinkConfig configFromShape(const OFDMParams& ofdm, size_t n_data, uint8_t K, size_t symbols,
                                  uint8_t pls_copies, double preamble_interval_s,
                                  int fallback_tx_mode, const std::string& who) {
    CarrierLinkConfig cfg;
    cfg.ofdm = ofdm;
    cfg.frame.data_cells_per_symbol = n_data;
    cfg.frame.pls_copies = pls_copies;
    cfg.frame.preamble_long_syms = K;
    cfg.frame.symbols_per_frame = symbols;
    {
        const std::string why = frameTooLong(cfg, n_data);
        if (!why.empty())
            throw std::invalid_argument("makeCarrierLinkConfig: " + who + " needs a frame of " +
                                        std::to_string(symbols) + " OFDM symbols. " + why);
    }
    cfg.preamble_every_frames = 0;
    if (preamble_interval_s > 0.0) {
        const double frame_s = static_cast<double>(symbols) * ofdm.symbolDuration();
        const double n = std::round(preamble_interval_s / frame_s);
        cfg.preamble_every_frames = static_cast<uint32_t>(std::max(1.0, n));
    }
    if (fallback_tx_mode >= 0 && !linkFrameGeometry(cfg.frame, cfg.tx_mode).ok)
        cfg.tx_mode = static_cast<uint8_t>(fallback_tx_mode);
    return cfg;
}

}  // namespace

CarrierLinkConfig makeCarrierLinkConfig(const OFDMParams& ofdm,
                                        const LinkFrameProfile& profile,
                                        double preamble_interval_s) {
    if (profile.K < 2 || profile.K > 16)
        throw std::invalid_argument(
            "The preamble must have between 2 and 16 long symbols (asked for " +
            std::to_string(profile.K) + ").");
    if (profile.symbols == 0)
        throw std::invalid_argument("makeCarrierLinkConfig: the frame profile has no OFDM symbols.");
    if (profile.pls_copies == 0)
        throw std::invalid_argument("makeCarrierLinkConfig: the frame profile has no PLS copies.");
    if (profile.floor_mode >= 0 &&
        (profile.floor_mode > 255 || !linkMode(static_cast<uint8_t>(profile.floor_mode))))
        throw std::invalid_argument("makeCarrierLinkConfig: the floor mode " +
                                    std::to_string(profile.floor_mode) +
                                    " is not defined in the link mode table.");
    const SubcarrierAllocation alloc = computeAllocation(ofdm);  // throws on an invalid plan
    if (alloc.dataCount() == 0)
        throw std::invalid_argument("makeCarrierLinkConfig: the allocation has no data carriers.");
    CarrierLinkConfig cfg = configFromShape(ofdm, alloc.dataCount(), profile.K, profile.symbols,
                                            profile.pls_copies, preamble_interval_s,
                                            profile.floor_mode, "the declared modes");
    if (profile.floor_mode >= 0) {
        const LinkFrameGeometry g = linkFrameGeometry(cfg.frame, static_cast<uint8_t>(profile.floor_mode));
        if (!g.ok || g.codewords < 1)
            throw std::invalid_argument("makeCarrierLinkConfig: a frame of " +
                                        std::to_string(profile.symbols) + " OFDM symbols holds no codeword of "
                                        "the floor mode " + std::to_string(profile.floor_mode) + " (" +
                                        g.reason + ").");
    }
    return cfg;
}

CarrierLinkConfig makeCarrierLinkConfig(const OFDMParams& ofdm,
                                        uint8_t most_robust_mode,
                                        double frame_target_s,
                                        double preamble_interval_s,
                                        int preamble_floor_mode,
                                        uint8_t preamble_long_syms) {
    if (preamble_long_syms != 0 && (preamble_long_syms < 2 || preamble_long_syms > 16))
        throw std::invalid_argument(
            "The preamble must have between 2 and 16 long symbols (asked for " +
            std::to_string(preamble_long_syms) + ").");
    if (!linkMode(most_robust_mode))
        throw std::invalid_argument("makeCarrierLinkConfig: mode " +
                                    std::to_string(most_robust_mode) +
                                    " is not defined in the link mode table.");
    if (preamble_floor_mode >= 0 &&
        (preamble_floor_mode > 255 || !linkMode(static_cast<uint8_t>(preamble_floor_mode))))
        throw std::invalid_argument("makeCarrierLinkConfig: the preamble floor mode " +
                                    std::to_string(preamble_floor_mode) +
                                    " is not defined in the link mode table.");
    const SubcarrierAllocation alloc = computeAllocation(ofdm);  // throws on an invalid plan
    if (alloc.dataCount() == 0)
        throw std::invalid_argument("makeCarrierLinkConfig: the allocation has no data carriers.");

    LinkFrameProfile prof;
    prof.floor_mode = preamble_floor_mode;
    prof.pls_copies = linkPlsCopiesFor(most_robust_mode);
    if (preamble_long_syms != 0) {
        prof.K = preamble_long_syms;
    } else {
        // The floor mode's rule where one is given, and in every case at least
        // the long symbols the receiver needs to acquire the block at all.
        const uint8_t k = preamble_floor_mode >= 0
            ? linkPreambleLongSymsFor(static_cast<uint8_t>(preamble_floor_mode), ofdm)
            : linkPreambleMinLongSyms(ofdm);
        if (k == 0)
            throw std::invalid_argument(
                "makeCarrierLinkConfig: the carrier has " + std::to_string(alloc.dataCount()) +
                " data carriers, too few for a preamble the receiver can acquire (16 long symbols "
                "give at most " + std::to_string(16 * alloc.dataCount()) +
                "). Widen the carrier.");
        prof.K = std::max<uint8_t>(k, 2);
    }

    size_t s0 = 1;
    if (frame_target_s > 0.0)
        s0 = std::max<size_t>(1, static_cast<size_t>(std::ceil(frame_target_s / ofdm.symbolDuration() - 1e-9)));
    LinkFrameConfig fc;
    fc.data_cells_per_symbol = alloc.dataCount();
    fc.pls_copies = prof.pls_copies;
    fc.preamble_long_syms = prof.K;
    std::string last_reason;
    prof.symbols = linkMinFrameSymbols(fc, most_robust_mode, s0, &last_reason);
    if (prof.symbols == 0)
        throw std::invalid_argument("makeCarrierLinkConfig: no frame of up to 4096 OFDM symbols holds a codeword of mode " +
                                    std::to_string(most_robust_mode) + " (" + last_reason +
                                    "). The carrier has " + std::to_string(alloc.dataCount()) +
                                    " data carriers, too few for that mode. Widen the carrier, "
                                    "or choose a less robust most-robust mode.");
    return configFromShape(ofdm, alloc.dataCount(), prof.K, prof.symbols, prof.pls_copies,
                           preamble_interval_s, most_robust_mode,
                           "mode " + std::to_string(most_robust_mode));
}

CarrierLinkConfig makeCarrierLinkConfig(const OFDMParams& ofdm, const CarrierModes& modes) {
    if (modes.declared.empty())
        throw std::invalid_argument("The carrier declares no mode: give at least one.");
    if (modes.preamble_long_syms != 0 && (modes.preamble_long_syms < 2 || modes.preamble_long_syms > 16))
        throw std::invalid_argument("The preamble must have between 2 and 16 long symbols (asked for " +
                                    std::to_string(modes.preamble_long_syms) + ").");
    int floor_mode = -1;
    float lowest = 0.f;
    for (const uint8_t m : modes.declared) {
        if (!linkMode(m))
            throw std::invalid_argument("Mode " + std::to_string(m) +
                                        " is not defined in the link mode table.");
        const float loss = linkModeLossPointDb(m);
        if (floor_mode < 0 || loss < lowest || (loss == lowest && m < floor_mode)) {
            floor_mode = m;
            lowest = loss;
        }
    }
    const SubcarrierAllocation alloc = computeAllocation(ofdm);  // throws on an invalid plan
    if (alloc.dataCount() == 0)
        throw std::invalid_argument("The allocation has no data carriers: widen the occupied band "
                                    "or reduce the pilot count.");

    CarrierLinkConfig cfg;
    cfg.ofdm = ofdm;
    cfg.air.on = true;
    cfg.air.interleaver_seed = modes.interleaver_seed;
    uint8_t K = modes.preamble_long_syms;
    uint8_t copies = 1;
    for (const uint8_t m : modes.declared) {
        copies = std::max(copies, linkPlsCopiesFor(m));
        if (modes.preamble_long_syms == 0) K = std::max(K, linkPreambleLongSymsFor(m, ofdm));
    }
    if (modes.preamble_long_syms == 0 &&
        linkPreambleLongSymsFor(static_cast<uint8_t>(floor_mode), ofdm) == 0)
        throw std::invalid_argument(tooNarrowForPreamble(alloc.dataCount()));
    cfg.air.preamble_long_syms = K;
    cfg.air.preamble_forced = modes.preamble_long_syms != 0;
    cfg.air.plan = airPlanFromOfdm(ofdm);
    cfg.air.frame = airFrame(cfg.air.plan);
    if (!cfg.air.frame.ok) throw std::invalid_argument(cfg.air.frame.reason);
    const AirPreamble pre = airPreamble(cfg.air.plan, K);
    if (!pre.ok) throw std::invalid_argument(pre.reason);
    cfg.air.preamble_every_frames = pre.P_pre;

    auto pilots = std::make_shared<AirPilotPlan>();
    std::string why;
    if (!makeAirPilotPlan(ofdm, *pilots, why, modes.interleaver_seed))
        throw std::invalid_argument(pilotRefusal(why));
    cfg.air.pilots = std::move(pilots);

    cfg.frame.data_cells_per_symbol = alloc.dataCount();
    cfg.frame.symbols_per_frame = static_cast<size_t>(cfg.air.frame.symbols);
    cfg.frame.preamble_long_syms = K;
    cfg.frame.pls_copies = copies;
    cfg.frame.interleaver_seed = modes.interleaver_seed;
    cfg.preamble_every_frames = pre.P_pre;
    cfg.tx_mode = static_cast<uint8_t>(floor_mode);
    why = validateCarrierLinkConfig(cfg);
    if (!why.empty()) throw std::invalid_argument(why);
    return cfg;
}

std::string carrierLinkProblem(const OFDMParams& o, bool stream_air) {
    SubcarrierAllocation alloc;
    try {
        alloc = computeAllocation(o);
    } catch (const std::exception&) {
        return std::string();   // the plan's own refusal names it
    }
    return carrierLinkProblemOfCounts(o, alloc.dataCount(), alloc.pilotCount(), stream_air);
}

std::string carrierLinkProblemOfCounts(const OFDMParams& o, size_t n_data, size_t n_pilots, bool stream_air) {
    if (n_data == 0) return std::string();
    // The counts are tested from the functions the builder uses, without
    // building a link: this runs inside plan searches.
    const uint8_t k_min = linkPreambleMinLongSymsOfCounts(n_data, n_data + n_pilots, o.fft_size);
    if (o.cpLength() > o.fft_size / 2 || k_min == 0) {
        // Either format refuses it; the builder states the refusal, and any
        // table mode serves to ask it.
        for (unsigned m = 0; m < 256; ++m) {
            if (!linkMode(static_cast<uint8_t>(m))) continue;
            try {
                (void)makeCarrierLinkConfig(o, CarrierModes{{static_cast<uint8_t>(m)}});
            } catch (const std::invalid_argument& e) {
                return e.what();
            }
            break;
        }
        return std::string();
    }
    if (!stream_air) return std::string();
    // In the builder's order, so that the sentence is the one it would give.
    const AirPlan plan = airPlanFromOfdm(o, n_data);
    const AirFrame frame = airFrame(plan);
    if (!frame.ok) return frame.reason;
    const AirPreamble pre = airPreamble(plan, k_min);
    if (!pre.ok) return pre.reason;
    const std::string pilots = airPilotPlanLimits(o, n_data, n_pilots);
    if (!pilots.empty()) return pilotRefusal(pilots);
    return tuneInHoldProblem(o, static_cast<size_t>(frame.symbols), pre.P_pre, k_min);
}

std::string carrierModeProblem(const CarrierLinkConfig& cfg, uint8_t mode) {
    const std::string name = "Mode " + std::to_string(mode);
    if (!linkMode(mode)) return name + " is not defined in the link mode table: choose a mode from the table.";
    if (!cfg.air.on) {
        const LinkFrameGeometry g = linkFrameGeometry(cfg.frame, mode);
        return g.ok ? std::string() : name + " does not fit this frame (" + g.reason + ").";
    }
    const AirModeInfo info = airModeInfo(mode);
    if (!info.defined)
        return name + " cannot carry a payload: its outer code does not fit its codeword. "
                      "Choose another mode.";
    // airNetRate gives a rate for a mode whose interleaver is refused, so the
    // interleaver is asked first.
    const AirInterleaver il = airInterleaver(cfg.air.plan, info, AirFraming::Broadcast);
    if (!il.ok) return name + " cannot be sent on this carrier. " + il.reason;
    const AirRate rate = airNetRate(cfg.air.plan, mode, AirStage::StageA, kAirPreambleRestarts,
                                    cfg.air.preamble_long_syms);
    if (!rate.ok) return name + " cannot be sent on this carrier. " + rate.reason;
    if (rate.payload_bytes == 0)
        return name + " carries no payload on this carrier: choose a more compact mode.";
    if (!cfg.air.preamble_forced) {
        // A receiver at this mode's loss point does not find a shorter one.
        const uint8_t need = linkPreambleLongSymsFor(mode, cfg.ofdm);
        if (need == 0) return tooNarrowForPreamble(cfg.air.plan.data_cells);
        if (need > cfg.air.preamble_long_syms)
            return name + " needs a preamble of " + std::to_string(need) +
                   " long symbols and this carrier sends " + std::to_string(cfg.air.preamble_long_syms) +
                   ": declare the mode when the carrier is set up.";
    }
    return {};
}

std::string validateCarrierLinkConfig(const CarrierLinkConfig& cfg) {
    SubcarrierAllocation alloc;
    try {
        alloc = computeAllocation(cfg.ofdm);
    } catch (const std::exception& e) {
        return std::string("The subcarrier allocation is not valid (") + e.what() +
               "): change the FFT size, the guard carriers, or the carrier runs.";
    }
    if (alloc.dataCount() == 0)
        return "The allocation has no data carriers: widen the occupied band or reduce the pilot count.";
    if (cfg.ofdm.fft_size < 8 || (cfg.ofdm.fft_size & (cfg.ofdm.fft_size - 1)) != 0)
        return "The FFT size must be a power of two and at least 8.";
    if (cfg.ofdm.cpLength() > cfg.ofdm.fft_size / 2)
        return "The cyclic prefix of " + std::to_string(cfg.ofdm.cpLength()) +
               " samples is longer than half the FFT size (" + std::to_string(cfg.ofdm.fft_size) +
               "): the receiver cannot place its window with it. Shorten the cyclic prefix.";
    if (cfg.frame.data_cells_per_symbol != alloc.dataCount())
        return "The frame is set up for " + std::to_string(cfg.frame.data_cells_per_symbol) +
               " data cells per symbol but the allocation has " +
               std::to_string(alloc.dataCount()) +
               " data carriers: rebuild the frame configuration from the allocation.";
    if (cfg.frame.symbols_per_frame == 0)
        return "The frame has no OFDM symbols: set at least one symbol per frame.";
    if (cfg.frame.pls_copies == 0)
        return "The frame has no PLS copies: at least one is needed.";
    if (cfg.frame.preamble_long_syms < 2 || cfg.frame.preamble_long_syms > 16)
        return "The preamble must have between 2 and 16 long symbols (asked for " +
               std::to_string(cfg.frame.preamble_long_syms) + ").";
    {
        // The search statistic the receiver acquires on is at most K x data
        // carriers (a noiseless block), and about half that at 0 dB Es/N0. A
        // preamble whose best case is under twice the acquisition threshold
        // (preambleSearchThresholdA for this K and the offset hypotheses of
        // the plan's search range) can never be found, so the plan is refused
        // rather than left to lock on nothing.
        const double k = static_cast<double>(cfg.frame.preamble_long_syms);
        const double best = k * static_cast<double>(alloc.dataCount());
        const double spacing_hz = static_cast<double>(cfg.ofdm.sample_rate ? cfg.ofdm.sample_rate : 48000u) /
                                  static_cast<double>(cfg.ofdm.fft_size);
        const double r_acc = cfg.cfo_acquisition_range_hz > 0.0 ? cfg.cfo_acquisition_range_hz / spacing_hz
                                                                : kCarrierDriftLimitSubcarriers;
        const double need = 2.0 * preambleSearchThresholdA(
            cfg.frame.preamble_long_syms, preambleSearchHypothesesFor(cfg.ofdm, r_acc + kSearchGuardSubcarriers), kAcquirePfaA);
        if (best < need)
            return "The preamble cannot be acquired: " + std::to_string(cfg.frame.preamble_long_syms) +
                   " long symbols on " + std::to_string(alloc.dataCount()) +
                   " data carriers give at most " + std::to_string(static_cast<int>(best)) +
                   ", and acquisition at 0 dB needs " + std::to_string(static_cast<int>(std::ceil(need))) +
                   (linkPreambleMinLongSyms(cfg.ofdm, r_acc) != 0
                        ? ": give the preamble at least " +
                              std::to_string(linkPreambleMinLongSyms(cfg.ofdm, r_acc)) + " long symbols."
                        : ": widen the carrier, 16 long symbols are not enough on it.");
    }
    if (cfg.air.on) {
        const std::string why = airFieldProblem(cfg, alloc);
        if (!why.empty()) return why;
        const std::string hold = tuneInHoldProblem(cfg.ofdm, static_cast<size_t>(cfg.air.frame.symbols),
                                                   cfg.air.preamble_every_frames, cfg.air.preamble_long_syms);
        if (!hold.empty()) return hold;
    } else {
        const std::string why = frameTooLong(cfg, alloc.dataCount());
        if (!why.empty()) return why;
    }
    if (!linkMode(cfg.tx_mode))
        return "The transmit mode " + std::to_string(cfg.tx_mode) +
               " is not defined in the link mode table: choose a mode from the table.";
    if (cfg.air.on) {
        const std::string why = carrierModeProblem(cfg, cfg.tx_mode);
        if (!why.empty()) return why;
    } else {
        const LinkFrameGeometry g = linkFrameGeometry(cfg.frame, cfg.tx_mode);
        if (!g.ok)
            return "The frame is too short or too long for transmit mode " +
                   std::to_string(cfg.tx_mode) + " (" + g.reason +
                   "): lengthen the frame, use fewer PLS copies, or choose a more compact mode.";
    }
    if (!std::isfinite(cfg.pooled_estimate_threshold_db))
        return "The pooled-estimate threshold must be a number of dB: set it to " +
               std::to_string(static_cast<int>(kPooledEstimateOffDb)) +
               " to turn the pooled estimate off.";
    if (cfg.cfo_acquisition_range_hz != 0.0) {
        const double range = cfg.cfo_acquisition_range_hz;
        if (!std::isfinite(range) || range < 0.0)
            return "The carrier-offset acquisition range must be a number of Hz of 0 or more: "
                   "set it to 0 to turn the wide search off.";
        const double rate = static_cast<double>(cfg.ofdm.sample_rate);
        if (!(rate > 0.0))
            return "The carrier-offset acquisition range needs the carrier's OFDM sample rate: "
                   "set the sample rate, or set the range to 0.";
        // The search covers +-(range + kSearchGuardSubcarriers) subcarriers
        // on a half-subcarrier grid; an offset of N / 2 subcarriers is the
        // same signal as -N / 2, so the search must stay inside half the
        // sample rate.
        const double spacing = rate / static_cast<double>(cfg.ofdm.fft_size);
        const double reach = rate / 2.0 - (kSearchGuardSubcarriers + 1.0) * spacing;
        if (range > reach)
            return "The acquisition range of +/-" + fmtHz(range) + " is more than the offset "
                   "search can tell apart at this sample rate and FFT size (an offset of half "
                   "the sample rate is the same signal as its negative): the most it covers is +/-" +
                   fmtHz(reach) + ". Lower the range, or raise the OFDM sample rate.";
    }
    return {};
}

double carrierNetBitrate(const CarrierLinkConfig& cfg, uint8_t mode) {
    if (cfg.air.on) {
        if (!carrierModeProblem(cfg, mode).empty()) return 0.0;
        return airNetRate(cfg.air.plan, mode, AirStage::StageA, kAirPreambleRestarts,
                          cfg.air.preamble_long_syms)
            .bitsPerSecond();
    }
    const LinkFrameGeometry g = linkFrameGeometry(cfg.frame, mode);
    if (!g.ok) return 0.0;
    const double sym_s   = cfg.ofdm.symbolDuration();
    const double frame_s = static_cast<double>(cfg.frame.symbols_per_frame) * sym_s;
    const double pre_s   = static_cast<double>(carrierPreambleSamples(cfg)) /
                           static_cast<double>(cfg.ofdm.sample_rate);
    // Air time between two preambles: the frames in between plus the preamble.
    const double interval = cfg.preamble_every_frames > 0
        ? static_cast<double>(cfg.preamble_every_frames) * frame_s + pre_s
        : 0.0;
    return linkNetBitrate(g, sym_s, carrierPreambleSamples(cfg), interval,
                          static_cast<double>(cfg.ofdm.sample_rate));
}

// =========================================================================
// CarrierLink
// =========================================================================

struct CarrierLink::Impl {
    CarrierLinkConfig cfg;
    CarrierTx         tx;
    CarrierRx         rx;
    explicit Impl(const CarrierLinkConfig& c) : cfg(c), tx(c), rx(c) {}
};

CarrierLink::CarrierLink(const CarrierLinkConfig& cfg) : impl_(std::make_unique<Impl>(cfg)) {}
CarrierLink::~CarrierLink() = default;

CarrierTx& CarrierLink::tx() { return impl_->tx; }
CarrierRx& CarrierLink::rx() { return impl_->rx; }
const CarrierTx& CarrierLink::tx() const { return impl_->tx; }
const CarrierRx& CarrierLink::rx() const { return impl_->rx; }
const CarrierLinkConfig& CarrierLink::config() const { return impl_->cfg; }

} // namespace gw
