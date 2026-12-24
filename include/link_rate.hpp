#pragma once
/**
 * @file link_rate.hpp
 * @brief The net bit rate of a carrier as the link has it: the same
 *        configuration the engine builds, judged by the same checks, and the
 *        rate of carrierNetBitrate(). Every readout takes its figure here.
 */

#include "air_codeword.hpp"
#include "air_frame.hpp"
#include "app_state.hpp"
#include "carrier_link.hpp"
#include "config_json.hpp"
#include "link_modes.hpp"
#include "reed_solomon.hpp"

#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>

namespace gw {

// =========================================================================
// The transmit queue's bound (a configuration rule the engine and the
// readouts share)
// =========================================================================

/** Seconds of audio the engine keeps queued ahead of the device, and the most it goes up to when it
 *  takes longer to come back to the queue (two carriers whose frames are built at once, a busy or
 *  slow computer). */
inline constexpr double kTxLeadSeconds = 0.10;
inline constexpr double kTxLeadMaxSeconds = 0.50;
/** Longest transmit queue the engine asks of the audio device, in seconds. */
inline constexpr double kTxRingMaxSeconds = 40.0;

/** Seconds the transmit queue needs for one frame of `cfg` with its preamble. */
inline double carrierTxRingSeconds(const CarrierLinkConfig& cfg) {
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    return kTxLeadMaxSeconds + 0.05 +
           static_cast<double>(carrierPreambleSamples(cfg) + carrierFrameSamples(cfg) +
                               3 * cfg.ofdm.symbolLength()) / fs;
}

/** Empty when the queue can hold a frame of `cfg`; otherwise the sentence. */
inline std::string carrierTxRingProblem(const CarrierLinkConfig& cfg) {
    const double s = carrierTxRingSeconds(cfg);
    if (s <= kTxRingMaxSeconds) return {};
    char m[256];
    std::snprintf(m, sizeof(m), "A frame of this carrier needs %.0f s in the transmit queue of the audio device, "
                  "which holds at most %.0f s; use a wider band or a larger subcarrier spacing.", s, kTxRingMaxSeconds);
    return m;
}

// =========================================================================
// The rate
// =========================================================================

/** The one sentence that refuses hierarchical modulation: the engine says it
 *  and every readout gives it. */
inline constexpr const char* kHierRefusalText =
    "Hierarchical modulation is not available on this air interface "
    "yet; turn it off in the TX panel to transmit and receive.";

/** What a carrier delivers, and where the rest of its gross rate goes.
 *  gross_bps is data carriers x bits / symbol duration (the cyclic prefix and
 *  the pilots are already outside it), and
 *  gross - repeat - code - outer - preamble - packet = net. */
struct LinkRate {
    std::string refusal;          ///< why the carrier cannot run ("" = it runs); no figure is set then
    bool    ok = false;
    uint8_t mode = 0;             ///< link mode table index
    bool    outer_code = false;   ///< the mode table gives the mode an outer code
    double  gross_bps = 0.0;
    double  repeat_bps = 0.0;     ///< copies of each codeword (modes that repeat)
    double  code_bps = 0.0;       ///< inner code parity
    double  outer_bps = 0.0;      ///< outer code parity
    double  preamble_bps = 0.0;   ///< air time of the preambles
    double  packet_bps = 0.0;     ///< codeword headers and checks, cells left over
    double  net_bps = 0.0;        ///< carrierNetBitrate()
    double  layer_bps[2] = {};    ///< of it, the strong layer (Mid) and the weak one (Side; 0 in a uniform mode)
    double  occupied_hz = 0.0;    ///< active subcarriers x spacing
    double  spectral_eff = 0.0;   ///< net_bps / occupied_hz
    double  frame_s = 0.0;        ///< air time of one frame with its preamble
};

/** The settings the rate depends on, copied out of AppState so that the figure
 *  is worked out without the lock. */
struct LinkRateInputs {
    OFDMParams  ofdm;
    FrameParams frame;
    ModemConfig modem;
    std::optional<CarrierSpec> plan1;
    CarrierState carrier2;
    ChannelRoute tx_route, rx_route;
    double   injection_percent = 0.0;
    uint32_t carrier1_streams = 0;
    uint32_t enabled_streams = 0;
    float    papr_reserve_fraction = 0.f;
    bool     hier_enabled = false;
};

/** Caller holds state.mtx. */
inline LinkRateInputs linkRateInputs(const AppState& s) {
    LinkRateInputs in;
    in.ofdm     = s.ofdm;
    in.frame    = s.frame;
    in.modem    = s.modem;
    in.plan1    = s.plan1;
    in.carrier2 = s.carrier2;
    in.tx_route = s.carrier1_tx_route;
    in.rx_route = s.carrier1_rx_route;
    in.injection_percent = s.carrier1_injection_percent;
    in.carrier1_streams  = s.carrier1StreamMask();
    for (size_t i = 0; i < MAX_STREAMS; ++i)
        if (s.stream_configs[i].enabled) in.enabled_streams |= (1u << i);
    in.papr_reserve_fraction = s.papr_reserve_fraction;
    in.hier_enabled = s.hier.enabled;
    return in;
}

/** The inputs a preset would run with once loaded: its own carrier alone, with
 *  the preamble pin the session holds (applyPreset keeps it). Caller holds
 *  state.mtx. */
inline LinkRateInputs presetRateInputs(const AppState& s, const PresetConfig& p) {
    LinkRateInputs in = linkRateInputs(s);
    const uint8_t pin = in.frame.profile_long_syms;
    in.ofdm  = p.ofdm;
    in.frame = p.frame;
    in.frame.profile_long_syms = pin;
    in.modem = p.modem;
    in.plan1.reset();
    in.carrier2.enabled = false;
    in.hier_enabled = false;   // judged apart from what the session has switched on
    return in;
}

namespace detail {

/** The configuration the engine builds for a carrier whose numerology is `o`.
 *  Returns the sentence that refuses it, or "". */
inline std::string rateLinkConfig(const OFDMParams& o, const FrameParams& frame,
                                  const std::optional<CarrierSpec>& plan, int mode,
                                  CarrierLinkConfig& out) {
    try {
        CarrierModes m;
        m.declared = {static_cast<uint8_t>(mode)};
        if (frame.profile_long_syms != 0)
            m.preamble_long_syms =
                static_cast<uint8_t>(preambleLongSymsOfPlan(o, m.declared, frame));
        out = makeCarrierLinkConfig(o, m);
    } catch (const std::invalid_argument& e) {
        return e.what();
    }
    out.tx_mode = static_cast<uint8_t>(mode);
    out.cfo_acquisition_range_hz = plan.has_value() ? plan->cfo_acquisition_range_hz : 0.0;
    const std::string ring = carrierTxRingProblem(out);
    if (!ring.empty()) return ring;
    return validateCarrierLinkConfig(out);
}

} // namespace detail

/** The rate of carrier `index` (0 = carrier 1, 1 = carrier 2). Two carriers
 *  start together or not at all, so a refusal of either refuses both. Never
 *  throws. */
inline LinkRate carrierLinkRate(const LinkRateInputs& in, size_t index) {
    LinkRate r;
    const bool two = in.carrier2.enabled;
    if (index > 1 || (index == 1 && !two)) {
        r.refusal = "Carrier 2 is off.";
        return r;
    }
    if (in.hier_enabled) {
        r.refusal = kHierRefusalText;
        return r;
    }
    try {
        // The numerology as the engine takes it over (syncConfig, initDSP):
        // the bandwidth target resolved, and peak reduction on carrier 1 only.
        AppState s;
        s.ofdm  = in.ofdm;
        s.frame = in.frame;
        s.modem = in.modem;
        s.plan1 = in.plan1;
        s.carrier2 = in.carrier2;
        s.carrier1_tx_route = in.tx_route;
        s.carrier1_rx_route = in.rx_route;
        s.carrier1_injection_percent = in.injection_percent;
        if (s.modem.signal_bw == 0.f && !s.plan1.has_value())
            s.modem.signal_bw = autoSignalBandwidthHz(s.modem.sample_rate, s.modem.center_freq);
        s.ofdm.target_bw_hz = s.modem.signal_bw;
        s.ofdm.papr_reserve_fraction = in.papr_reserve_fraction;
        s.carrier2.ofdm.papr_reserve_fraction = 0.f;
        if (s.carrier2.ofdm.target_bw_hz == 0.f && !s.carrier2.plan.has_value())
            s.carrier2.ofdm.target_bw_hz = autoSignalBandwidthHz(
                s.modem.sample_rate, static_cast<float>(s.carrier2.center_hz));

        const int modes[2] = {linkModeOf(s.ofdm, s.frame), linkModeOf(s.carrier2.ofdm, s.carrier2.frame)};
        const size_t n = two ? 2u : 1u;
        for (size_t i = 0; i < n; ++i)
            if (modes[i] < 0) {
                r.refusal = "Carrier " + std::to_string(i + 1) +
                            "'s modulation and code rate are not a mode of this air interface; "
                            "choose another pair (for example QPSK 1/2).";
                return r;
            }
        r.refusal = carriersProblem(s);
        if (!r.refusal.empty()) return r;
        if (two) {
            const uint32_t claim = in.enabled_streams & in.carrier2.stream_mask;
            if (claim == 0) {
                r.refusal = "Carrier 2 carries no enabled stream; assign one in the stream "
                            "panel or turn carrier 2 off.";
                return r;
            }
            if (in.carrier1_streams == 0) {
                r.refusal = "Carrier 1 carries no enabled stream (carrier 2 claims them all); "
                            "leave at least one stream to carrier 1 or turn carrier 2 off.";
                return r;
            }
        }
        CarrierLinkConfig cfg, other;
        for (size_t i = 0; i < n; ++i) {
            const std::string why = detail::rateLinkConfig(
                i == 0 ? s.ofdm : s.carrier2.ofdm, i == 0 ? s.frame : s.carrier2.frame,
                i == 0 ? s.plan1 : s.carrier2.plan, modes[i], i == index ? cfg : other);
            if (!why.empty()) {
                r.refusal = why;
                return r;
            }
        }

        const uint8_t mode = static_cast<uint8_t>(modes[index]);
        const AirFrame frame = airFrame(cfg.air.plan);
        r.mode = mode;
        r.net_bps = carrierNetBitrate(cfg, mode);
        // The layers share the cells, and each is coded as its own mode.
        const int layers = linkMode(mode)->hierarchy != 0 ? 2 : 1;
        for (int i = 0; i < layers; ++i) {
            const uint8_t base = linkModeOfLayer(mode, i);
            const AirModeInfo info = airModeInfo(base);
            const AirRate rate = airNetRate(cfg.air.plan, base, AirStage::StageA,
                                            kAirPreambleRestarts, cfg.air.preamble_long_syms);
            const RSOuterPlan rs = planRSOuter(static_cast<size_t>(info.k / 8), info.rs_outer);
            r.layer_bps[i] = layerNetBitrate(cfg, mode, i);
            r.outer_code = r.outer_code || info.rs_outer;
            const double gross = static_cast<double>(cfg.air.plan.data_cells) *
                                 static_cast<double>(info.bps) / cfg.ofdm.symbolDuration();
            const double once = gross / static_cast<double>(info.r);
            const double coded = once * static_cast<double>(info.k) / static_cast<double>(info.n_tx);
            const double outer = coded * static_cast<double>(rs.data_bytes) /
                                 static_cast<double>(info.k / 8);
            const double framed = outer * static_cast<double>(frame.superframe_samples) /
                                  static_cast<double>(rate.air_samples);
            r.gross_bps    += gross;
            r.repeat_bps   += gross - once;
            r.code_bps     += once - coded;
            r.outer_bps    += coded - outer;
            r.preamble_bps += outer - framed;
            r.packet_bps   += framed - r.layer_bps[i];
        }
        r.occupied_hz = static_cast<double>(carrierCounts(cfg.ofdm).active) *
                        cfg.ofdm.subcarrierSpacing();
        r.spectral_eff = r.occupied_hz > 0.0 ? r.net_bps / r.occupied_hz : 0.0;
        r.frame_s = static_cast<double>(carrierPreambleSamples(cfg) + carrierFrameSamples(cfg)) /
                    static_cast<double>(cfg.ofdm.sample_rate);
        r.ok = true;
    } catch (const std::exception& e) {
        r = LinkRate{};
        r.refusal = e.what();
    }
    return r;
}

/** What the running engine refused overrides a rate that looks fine from the
 *  settings alone (a device rate, or the routing). */
inline void applyEngineRefusal(LinkRate& r, const std::string& refusal) {
    if (!r.ok || refusal.empty()) return;
    r = LinkRate{};
    r.refusal = refusal;
}

} // namespace gw
