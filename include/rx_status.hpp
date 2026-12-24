/**
 * @file rx_status.hpp
 * @brief The receive status line of one carrier, from what the engine published.
 *        Every place that shows the line takes its words from here.
 */
#pragma once

#include "link_modes.hpp"
#include "snr_calculator.hpp"
#include "types.hpp"

#include <limits>
#include <string>

namespace gw {

inline std::string rxStatusText(const ModemStats& s) {
    switch (s.rx_status) {
        case RxStatus::Searching: break;
        case RxStatus::Acquiring: return "Signal found, acquiring...";
        case RxStatus::TooWeak:   return "Signal found, too weak";
        case RxStatus::Receiving:
            if (const LinkMode* m = linkMode(s.rx_mode))
                return std::string(modulationName(m->mod)) + " " + fecRateName(m->rate);
            break;
    }
    return "Searching...";
}

/** Take every figure of the received signal out of `s`: the line says
 *  "Searching..." and the readouts show a dash. Counters stay. */
inline void clearRxReadouts(ModemStats& s) {
    const float none = std::numeric_limits<float>::quiet_NaN();
    s.rx_status        = RxStatus::Searching;
    s.rx_mode          = 0;
    s.snr_db           = none;
    s.evm_percent      = none;
    s.cfo_total_hz     = none;
    s.clock_ppm        = none;
    s.ber_estimate     = none;
    s.integer_cfo_bins = 0;
}

} // namespace gw
