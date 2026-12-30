/**
 * @file rx_status.hpp
 * @brief The receive status line of one carrier, from what the engine published.
 *        Every place that shows the line takes its words from here.
 */
#pragma once

#include "link_modes.hpp"
#include "snr_calculator.hpp"
#include "types.hpp"

#include <cmath>
#include <limits>
#include <string>

namespace gw {

inline std::string rxStatusText(const ModemStats& s) {
    switch (s.rx_status) {
        case RxStatus::Searching: break;
        case RxStatus::Acquiring: return "Signal found, acquiring...";
        case RxStatus::TooWeak:   return "Signal found, too weak";
        case RxStatus::Receiving:
            if (linkMode(s.rx_mode))
                return linkModeName(s.rx_mode);
            break;
    }
    return "Searching...";
}

/** " in 14 s", " in 2 min 5 s", or " now". */
inline std::string timeLeftText(float seconds) {
    const long left = std::lround(seconds);
    if (left <= 0) return " now";
    if (left < 120) return " in " + std::to_string(left) + " s";
    return " in " + std::to_string(left / 60) + " min " + std::to_string(left % 60) + " s";
}

/** The line about an announced mode change, empty when there is none. It is
 *  shown and never spoken or sounded. `carrier` names the carrier (1 or 2), 0
 *  for a station with one. */
inline std::string modeChangeText(const ModemStats& s, int carrier = 0) {
    if (s.change_mode < 0) return {};
    const uint8_t mode = static_cast<uint8_t>(s.change_mode);
    const LinkMode* to = linkMode(mode);
    if (!to) return {};
    std::string text = carrier > 0 ? "Carrier " + std::to_string(carrier) + ": " : std::string();
    if (s.change_now) return text + "Now " + linkModeName(mode);
    return text + "Mode changes to " + linkModeName(mode) + timeLeftText(s.change_seconds);
}

/** The same for a station: `two` is null with one carrier. With two, each
 *  line names its carrier. */
inline std::string modeChangeLines(const ModemStats& one, const ModemStats* two) {
    std::string text = modeChangeText(one, two ? 1 : 0);
    if (two) {
        const std::string second = modeChangeText(*two, 2);
        if (!text.empty() && !second.empty()) text += "\n";
        text += second;
    }
    return text;
}

/** The transmitter's own line while a change of mode is scheduled, empty
 *  otherwise: listeners are told of it first, so it takes effect later. */
inline std::string txChangeText(const ModemStats& s, int carrier = 0) {
    if (s.tx_change_mode < 0 || !linkMode(static_cast<uint8_t>(s.tx_change_mode)) || !linkMode(s.tx_mode_now)) return {};
    return (carrier > 0 ? "Carrier " + std::to_string(carrier) + ": still " : std::string("Still ")) +
           linkModeName(s.tx_mode_now) + ", " + linkModeName(static_cast<uint8_t>(s.tx_change_mode)) +
           timeLeftText(s.tx_change_seconds) +
           (s.tx_change_then >= 0 ? ", then " + linkModeName(static_cast<uint8_t>(s.tx_change_then)) : std::string());
}

/** The same for a station: `two` is null with one carrier. */
inline std::string txChangeLines(const ModemStats& one, const ModemStats* two) {
    std::string text = txChangeText(one, two ? 1 : 0);
    if (two) {
        const std::string second = txChangeText(*two, 2);
        if (!text.empty() && !second.empty()) text += "\n";
        text += second;
    }
    return text;
}

/** Take every figure of the received signal out of `s`: the line says
 *  "Searching..." and the readouts show a dash. Counters stay. */
inline void clearRxReadouts(ModemStats& s) {
    const float none = std::numeric_limits<float>::quiet_NaN();
    s.rx_status        = RxStatus::Searching;
    s.rx_mode          = 0;
    s.change_mode         = -1;
    s.change_now          = false;
    s.change_seconds      = 0.f;
    s.snr_db           = none;
    s.evm_percent      = none;
    s.cfo_total_hz     = none;
    s.clock_ppm        = none;
    s.ber_estimate     = none;
    s.integer_cfo_bins = 0;
    s.layered          = false;
    s.stereo_too_weak  = false;
    s.side_confidence  = 0.f;
    s.layer_margin_db[0] = s.layer_margin_db[1] = none;
}

} // namespace gw
