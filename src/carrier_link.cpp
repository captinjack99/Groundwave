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

}  // namespace

size_t carrierPreambleSamples(const CarrierLinkConfig& cfg) {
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
            ? linkPreambleLongSymsFor(static_cast<uint8_t>(preamble_floor_mode), alloc.dataCount())
            : linkPreambleMinLongSyms(alloc.dataCount());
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
    if (cfg.ofdm.fft_size < 8 || (cfg.ofdm.fft_size % 4) != 0)
        return "The FFT size must be a multiple of 4 and at least 8 for the short training block.";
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
            cfg.frame.preamble_long_syms, preambleSearchHypotheses(r_acc + kSearchGuardSubcarriers), kAcquirePfaA);
        if (best < need)
            return "The preamble cannot be acquired: " + std::to_string(cfg.frame.preamble_long_syms) +
                   " long symbols on " + std::to_string(alloc.dataCount()) +
                   " data carriers give at most " + std::to_string(static_cast<int>(best)) +
                   ", and acquisition at 0 dB needs " + std::to_string(static_cast<int>(std::ceil(need))) +
                   (linkPreambleMinLongSyms(alloc.dataCount(), r_acc) != 0
                        ? ": give the preamble at least " +
                              std::to_string(linkPreambleMinLongSyms(alloc.dataCount(), r_acc)) + " long symbols."
                        : ": widen the carrier, 16 long symbols are not enough on it.");
    }
    {
        const std::string why = frameTooLong(cfg, alloc.dataCount());
        if (!why.empty()) return why;
    }
    if (!linkMode(cfg.tx_mode))
        return "The transmit mode " + std::to_string(cfg.tx_mode) +
               " is not defined in the link mode table: choose a mode from the table.";
    const LinkFrameGeometry g = linkFrameGeometry(cfg.frame, cfg.tx_mode);
    if (!g.ok)
        return "The frame is too short or too long for transmit mode " +
               std::to_string(cfg.tx_mode) + " (" + g.reason +
               "): lengthen the frame, use fewer PLS copies, or choose a more compact mode.";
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
