/**
 * @file param_edit.hpp
 * @brief The check every GUI edit of a modem field goes through.
 */
#pragma once
#include "../../include/config_json.hpp"

#include <string>
#include <vector>

namespace gw {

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
    return {};
}

} // namespace gw
