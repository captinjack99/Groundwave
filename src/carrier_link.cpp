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

// The plan, the frame, the preamble interval, and the pilot plan of cfg.air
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

    const AirPreamble pre = airPreamble(plan, a.preamble_long_syms);
    if (!pre.ok) return pre.reason;
    if (a.preambles > AirPreambles::None) return "The preamble setting is not one of the three there are.";
    if (a.preamble_every_frames != pre.P_pre)
        return differs("preamble interval in frames", a.preamble_every_frames, pre.P_pre);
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
    return kAirPreambleShortSymbols * cfg.ofdm.symbolLength();
}

size_t carrierPreambleSamples(const CarrierLinkConfig& cfg) {
    return carrierPreambleShortSamples(cfg) +
           static_cast<size_t>(cfg.air.preamble_long_syms) * cfg.ofdm.symbolLength();
}

size_t carrierFrameSamples(const CarrierLinkConfig& cfg) {
    return static_cast<size_t>(cfg.air.frame.symbols) * cfg.ofdm.symbolLength();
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
    cfg.air.interleaver_seed = modes.interleaver_seed;
    uint8_t K = modes.preamble_long_syms;
    for (const uint8_t m : modes.declared) {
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
    if (modes.preambles > AirPreambles::None) throw std::invalid_argument("The preamble setting is not one of the three there are.");
    cfg.air.preambles = modes.preambles;

    auto pilots = std::make_shared<AirPilotPlan>();
    std::string why;
    if (!makeAirPilotPlan(ofdm, *pilots, why, modes.interleaver_seed))
        throw std::invalid_argument(pilotRefusal(why));
    cfg.air.pilots = std::move(pilots);

    cfg.tx_mode = static_cast<uint8_t>(floor_mode);
    why = validateCarrierLinkConfig(cfg);
    if (!why.empty()) throw std::invalid_argument(why);
    return cfg;
}

std::string carrierLinkProblem(const OFDMParams& o) {
    SubcarrierAllocation alloc;
    try {
        alloc = computeAllocation(o);
    } catch (const std::exception&) {
        return std::string();   // the plan's own refusal names it
    }
    return carrierLinkProblemOfCounts(o, alloc.dataCount(), alloc.pilotCount());
}

std::string carrierLinkProblemOfCounts(const OFDMParams& o, size_t n_data, size_t n_pilots) {
    if (n_data == 0) return std::string();
    // The counts are tested from the functions the builder uses, without
    // building a link: this runs inside plan searches.
    const uint8_t k_min = linkPreambleMinLongSymsOfCounts(n_data, n_data + n_pilots, o.fft_size);
    if (o.cpLength() > o.fft_size / 2 || k_min == 0) {
        // The builder states the refusal, and any table mode serves to ask it.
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

namespace {

// Whether the stream of uniform mode `mode` (a layered mode's base mode) can be
// laid on this plan.
std::string streamModeProblem(const CarrierLinkConfig& cfg, uint8_t mode, const std::string& name) {
    const AirModeInfo info = airModeInfo(mode);
    if (!info.defined)
        return name + " cannot carry a payload: its outer code does not fit its codeword. "
                      "Choose another mode.";
    // airNetRate gives a rate for a mode whose interleaver is refused, so the
    // interleaver is asked first.
    const AirInterleaver il = airInterleaver(cfg.air.plan, info, AirFraming::Broadcast);
    if (!il.ok) return name + " cannot be sent on this carrier. " + il.reason;
    const AirRate rate = airNetRate(cfg.air.plan, mode, cfg.air.preambles, kAirPreambleRestarts,
                                    cfg.air.preamble_long_syms);
    if (!rate.ok) return name + " cannot be sent on this carrier. " + rate.reason;
    if (rate.payload_bytes == 0)
        return name + " carries no payload on this carrier: choose a more compact mode.";
    return {};
}

// Net bit/s of one layer by the plan alone, whatever the carrier declared.
double layerAirRate(const CarrierLinkConfig& cfg, uint8_t mode, int layer) {
    const LinkMode* m = linkMode(mode);
    if (!m || layer < 0 || layer > 1 || (layer == 1 && !m->hierarchy)) return 0.0;
    const uint8_t base = !m->hierarchy ? mode : layer ? m->lp_mode : m->hp_mode;
    const AirRate rate = airNetRate(cfg.air.plan, base, cfg.air.preambles, kAirPreambleRestarts,
                                    cfg.air.preamble_long_syms);
    return rate.ok ? rate.bitsPerSecond() : 0.0;
}

std::string fmtKbit(double bits_per_s) {
    const long tenths = std::lround(bits_per_s / 100.0);
    return std::to_string(tenths / 10) + "." + std::to_string(tenths % 10) + " kbit/s";
}

} // namespace

std::string carrierModeProblem(const CarrierLinkConfig& cfg, uint8_t mode) {
    const std::string name = "Mode " + std::to_string(mode);
    if (!linkMode(mode)) return name + " is not defined in the link mode table: choose a mode from the table.";
    const LinkMode& lm = *linkMode(mode);
    if (lm.hierarchy) {
        for (const uint8_t base : {lm.hp_mode, lm.lp_mode}) {
            const std::string why = streamModeProblem(cfg, base, name);
            if (!why.empty()) return why;
        }
    } else {
        const std::string why = streamModeProblem(cfg, mode, name);
        if (!why.empty()) return why;
    }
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
    if (cfg.air.preamble_long_syms < 2 || cfg.air.preamble_long_syms > 16)
        return "The preamble must have between 2 and 16 long symbols (asked for " +
               std::to_string(cfg.air.preamble_long_syms) + ").";
    {
        // The search statistic the receiver acquires on is at most K x data
        // carriers (a noiseless block), and about half that at 0 dB Es/N0. A
        // preamble whose best case is under twice the acquisition threshold
        // (preambleSearchThresholdA for this K and the offset hypotheses of
        // the plan's search range) can never be found, so the plan is refused
        // rather than left to lock on nothing.
        const double k = static_cast<double>(cfg.air.preamble_long_syms);
        const double best = k * static_cast<double>(alloc.dataCount());
        const double spacing_hz = static_cast<double>(cfg.ofdm.sample_rate ? cfg.ofdm.sample_rate : 48000u) /
                                  static_cast<double>(cfg.ofdm.fft_size);
        const double r_acc = cfg.cfo_acquisition_range_hz > 0.0 ? cfg.cfo_acquisition_range_hz / spacing_hz
                                                                : kCarrierDriftLimitSubcarriers;
        const double need = 2.0 * preambleSearchThresholdA(
            cfg.air.preamble_long_syms, preambleSearchHypothesesFor(cfg.ofdm, r_acc + kSearchGuardSubcarriers), kAcquirePfaA);
        if (best < need)
            return "The preamble cannot be acquired: " + std::to_string(cfg.air.preamble_long_syms) +
                   " long symbols on " + std::to_string(alloc.dataCount()) +
                   " data carriers give at most " + std::to_string(static_cast<int>(best)) +
                   ", and acquisition at 0 dB needs " + std::to_string(static_cast<int>(std::ceil(need))) +
                   (linkPreambleMinLongSyms(cfg.ofdm, r_acc) != 0
                        ? ": give the preamble at least " +
                              std::to_string(linkPreambleMinLongSyms(cfg.ofdm, r_acc)) + " long symbols."
                        : ": widen the carrier, 16 long symbols are not enough on it.");
    }
    {
        const std::string why = airFieldProblem(cfg, alloc);
        if (!why.empty()) return why;
        const std::string hold = tuneInHoldProblem(cfg.ofdm, static_cast<size_t>(cfg.air.frame.symbols),
                                                   cfg.air.preamble_every_frames, cfg.air.preamble_long_syms);
        if (!hold.empty()) return hold;
    }
    if (!linkMode(cfg.tx_mode))
        return "The transmit mode " + std::to_string(cfg.tx_mode) +
               " is not defined in the link mode table: choose a mode from the table.";
    {
        const std::string why = carrierModeProblem(cfg, cfg.tx_mode);
        if (!why.empty()) return why;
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
    return layerNetBitrate(cfg, mode, 0) + layerNetBitrate(cfg, mode, 1);
}

double layerNetBitrate(const CarrierLinkConfig& cfg, uint8_t mode, int layer) {
    if (!carrierModeProblem(cfg, mode).empty()) return 0.0;
    return layerAirRate(cfg, mode, layer);
}

size_t pairHoldPackets(const CarrierLinkConfig& cfg, double opus_frame_s) {
    if (!(opus_frame_s > 0.0)) return 0;
    double unit_s = 0.0;
    for (size_t i = 0; i < kLinkModeLayeredCount; ++i) {
        const LinkMode* m = linkMode(static_cast<uint8_t>(kLinkModeLayeredFrom + i));
        if (!m) continue;
        for (const uint8_t base : {m->hp_mode, m->lp_mode}) {
            const AirModeInfo info = airModeInfo(base);
            const AirInterleaver il = airInterleaver(cfg.air.plan, info, AirFraming::Broadcast);
            if (!il.ok) continue;
            const uint64_t cells = (il.robust ? 1u : il.K_b) * info.C;
            unit_s = std::max(unit_s, airCellsToSeconds(cfg.air.plan, cells));
        }
    }
    if (unit_s <= 0.0) return 0;
    // A receiver gets its packets a whole frame at a time. A Side one unit
    // behind its Mid arrives up to reach_s later, in whole frames. The hold
    // covers every unit of Mids that can complete in that time, and the frames
    // themselves with their preambles, whichever is longer. The receiver cannot
    // know how many are sent: it reckons with the most there can be.
    const double rate = static_cast<double>(cfg.ofdm.sample_rate);
    const double frame_s = static_cast<double>(carrierFrameSamples(cfg)) / rate;
    const double frames = std::ceil(unit_s / frame_s - 1e-9);
    const double reach_s = frames * frame_s;
    const double preambled_s =
        (frames * static_cast<double>(carrierFrameSamples(cfg)) +
         std::ceil(frames / cfg.air.preamble_every_frames) * static_cast<double>(carrierPreambleSamples(cfg))) / rate;
    const double span_s = std::max(preambled_s, std::ceil(reach_s / unit_s - 1e-9) * unit_s);
    return static_cast<size_t>(std::ceil(span_s / opus_frame_s - 1e-9)) + 1;
}

CarrierLayeredVoice carrierLayeredVoice(const CarrierLinkConfig& cfg, uint8_t mode) {
    const auto carries = [&cfg](uint8_t m) {
        return layerAirRate(cfg, m, 0) >= kCarrierLayerVoiceBitsPerS &&
               layerAirRate(cfg, m, 1) >= kCarrierLayerVoiceBitsPerS;
    };
    const std::string need = fmtKbit(kCarrierLayerVoiceBitsPerS);
    CarrierLayeredVoice r;
    bool any = false;
    for (size_t i = 0; i < kLinkModeLayeredCount && !any; ++i)
        any = carries(static_cast<uint8_t>(kLinkModeLayeredFrom + i));
    if (!any) {
        r.why = "This carrier is too narrow for stereo: no layered mode gives both Mid and Side the " +
                need + " that voice needs.";
        return r;
    }
    r.fit = CarrierVoiceFit::NotInThisMode;
    const std::string name = "Mode " + std::to_string(mode);
    r.why = carrierModeProblem(cfg, mode);
    if (!r.why.empty()) return r;
    if (!linkMode(mode)->hierarchy) {
        r.why = name + " has one layer: choose a layered mode to send Mid and Side.";
    } else if (!carries(mode)) {
        r.why = name + " gives Mid " + fmtKbit(layerAirRate(cfg, mode, 0)) + " and Side " +
                fmtKbit(layerAirRate(cfg, mode, 1)) + " on this carrier, and voice needs " + need +
                " in each: choose a faster layered mode.";
    } else {
        r.fit = CarrierVoiceFit::Fits;
    }
    return r;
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
