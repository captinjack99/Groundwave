/**
 * @file param_edit.hpp
 * @brief The check every GUI edit of a modem field goes through.
 */
#pragma once
#include "../../include/config_json.hpp"

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace gw {

/**
 * What the editor shows beside a carrier's frame-shape fields (FrameParams::
 * profile_long_syms and profile_symbols), for the configured mode alone:
 * `derived` is the shape the plan gives with both at 0 (empty when the carrier
 * has no mode or no frame to show); `problem` is the sentence frameProfileOfPlan
 * refuses a pinned value with, empty when nothing is pinned or the pin is fine.
 */
struct FrameProfileNote {
    std::string derived;
    std::string problem;
};

inline FrameProfileNote frameProfileNote(const OFDMParams& o, const FrameParams& f) {
    FrameProfileNote n;
    const int base = linkModeFor(o.modulation, f.fec_rate);
    if (base < 0) return n;
    const std::vector<uint8_t> declared{static_cast<uint8_t>(base)};
    try {
        const LinkFrameProfile p = linkFrameProfileFor(o, declared, 0.100);
        n.derived = std::to_string(static_cast<int>(p.K)) + " long symbols, " +
                    std::to_string(p.symbols) + " symbols";
    } catch (const std::invalid_argument& e) {
        // The carrier cannot be framed at all; the sentence says why, and a
        // pin cannot help it.
        n.derived = e.what();
        return n;
    }
    if (f.profile_long_syms != 0 || f.profile_symbols != 0) {
        try {
            (void)frameProfileOfPlan(o, declared, f, 0.100);
        } catch (const std::invalid_argument& e) {
            n.problem = e.what();
        }
    }
    return n;
}

/**
 * The first problem validateParams() finds in the parameter set a GUI edit
 * produced that it did not already find in the set before the edit; empty
 * when the edit is acceptable. A set that was already out of range before
 * the edit does not block unrelated edits. validateParams repairs what it
 * reports, so it is run on copies and its repairs are never applied.
 */
inline std::string paramEditProblem(const OFDMParams& o0, const FrameParams& f0,
                                    const ModemConfig& m0, bool plan_numerology,
                                    const OFDMParams& o1, const FrameParams& f1,
                                    const ModemConfig& m1) {
    // A planned carrier 1 gets its center and bandwidth from the plan, and
    // validateParams does not check them then. Refuse the edit instead of
    // letting the carrier move away from the plan the overlap and keep-out
    // checks run against.
    if (plan_numerology &&
        (m1.center_freq != m0.center_freq || m1.signal_bw != m0.signal_bw)) {
        return "Carrier 1 follows a band plan from the configuration file; "
               "edit the plan there.";
    }
    std::vector<std::string> before, after;
    {
        OFDMParams o = o0; FrameParams f = f0; ModemConfig m = m0;
        validateParams(o, f, m, "", before, plan_numerology);
    }
    {
        OFDMParams o = o1; FrameParams f = f1; ModemConfig m = m1;
        validateParams(o, f, m, "", after, plan_numerology);
    }
    for (const auto& a : after) {
        bool known = false;
        for (const auto& b : before) if (a == b) { known = true; break; }
        if (!known) return a;
    }
    // A frame shape pinned by this edit is held against what the configured
    // mode needs (VCM slots and the adaptive ladder add modes the engine
    // judges at start). A shape the carrier cannot be framed in at all, with
    // or without the pin, is not this edit's doing.
    if (f1.profile_long_syms != f0.profile_long_syms ||
        f1.profile_symbols != f0.profile_symbols) {
        const std::string pin = frameProfileNote(o1, f1).problem;
        if (!pin.empty()) return pin;
    }
    return {};
}

} // namespace gw
