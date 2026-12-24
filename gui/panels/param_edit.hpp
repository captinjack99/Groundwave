/**
 * @file param_edit.hpp
 * @brief The check every GUI edit of a modem field goes through.
 */
#pragma once
#include "../../include/config_json.hpp"
#include "../../include/link_rate.hpp"

#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace gw {

/**
 * What the editor shows beside a carrier's preamble field (FrameParams::
 * profile_long_syms), for the configured mode alone: `derived` is the count the
 * plan gives with the field at 0 (empty when the carrier has no mode); `problem`
 * is the sentence preambleLongSymsOfPlan refuses a pinned value with, empty when
 * nothing is pinned or the pin is fine.
 */
struct FrameProfileNote {
    std::string derived;
    std::string problem;
};

inline FrameProfileNote frameProfileNote(const OFDMParams& o, const FrameParams& f) {
    FrameProfileNote n;
    const int base = linkModeOf(o, f);
    if (base < 0) return n;
    const std::vector<uint8_t> declared{static_cast<uint8_t>(base)};
    try {
        FrameParams unpinned = f;
        unpinned.profile_long_syms = 0;
        n.derived = std::to_string(preambleLongSymsOfPlan(o, declared, unpinned)) + " long symbols";
    } catch (const std::invalid_argument& e) {
        // The carrier cannot be framed at all; the sentence says why, and a
        // pin cannot help it.
        n.derived = e.what();
        return n;
    }
    if (f.profile_long_syms != 0) {
        try {
            (void)preambleLongSymsOfPlan(o, declared, f);
        } catch (const std::invalid_argument& e) {
            n.problem = e.what();
        }
    }
    return n;
}

/** The long-symbol count automatic gives the configured mode on this carrier,
 *  the lowest a pin accepts; 0 when the carrier cannot be framed. */
inline unsigned derivedLongSyms(const OFDMParams& o, const FrameParams& f) {
    const int base = linkModeOf(o, f);
    if (base < 0) return 0;
    FrameParams unpinned = f;
    unpinned.profile_long_syms = 0;
    try {
        return preambleLongSymsOfPlan(o, {static_cast<uint8_t>(base)}, unpinned);
    } catch (const std::invalid_argument&) {
        return 0;
    }
}

/**
 * A pinned preamble belongs to the carrier, not to a modem preset. A preset
 * never stores it, and applying one leaves the carrier's pin as it is.
 * A preset whose modes need more than a kept pin allows is refused instead:
 * the sentence is the one the TX panel shows for the same pin. Empty when the
 * preset can be applied. The caller holds the state lock.
 */
inline std::string presetPinProblem(const AppState& s, int slot) {
    if (slot < 0 || slot >= static_cast<int>(NUM_PRESETS)) return {};
    const PresetConfig& pc = s.presets[static_cast<size_t>(slot)];
    if (!pc.valid) return {};
    if (s.frame.profile_long_syms == 0) return {};
    FrameParams f = pc.frame;
    f.profile_long_syms = s.frame.profile_long_syms;
    return frameProfileNote(pc.ofdm, f).problem;
}

/**
 * Loads preset `slot` onto carrier 1. When it does not, it changes nothing and
 * returns the sentence that says why: an empty slot, a value out of range,
 * modes that need a longer preamble than the pinned one, or carriers that can
 * run now and could not with the preset (carrier 2 in its way, for one), so
 * that a preset never takes a station off the air. Settings that cannot run
 * now are replaced by any preset. Takes state.mtx. Call it on the window's
 * thread, which alone edits the presets.
 */
inline std::string loadPreset(AppState& s, int slot) {
    if (slot < 0 || slot >= static_cast<int>(NUM_PRESETS)) return "There is no such slot.";
    LinkRateInputs now, then;
    {
        std::lock_guard<std::mutex> lock(s.mtx);
        const PresetConfig& pc = s.presets[static_cast<size_t>(slot)];
        if (!pc.valid) return "The slot is empty.";
        // A preset is guard-based (applyPreset clears the plan), so its
        // numerology is checked too.
        std::vector<std::string> errors;
        OFDMParams o = pc.ofdm; FrameParams f = pc.frame; ModemConfig m = pc.modem;
        validateParams(o, f, m, "", errors, false);
        if (!errors.empty()) return errors.front();
        const std::string pin = presetPinProblem(s, slot);
        if (!pin.empty()) return pin;
        now  = linkRateInputs(s);
        then = presetRateInputs(s, pc);
    }
    // Two carriers' filters are planned for this: not under the lock.
    const LinkRate rate = carrierLinkRate(then, 0);
    if (!rate.ok && carrierLinkRate(now, 0).ok) {
        then.carrier2.enabled = false;
        return now.carrier2.enabled && carrierLinkRate(then, 0).ok
                   ? rate.refusal + " With carrier 2 off this preset can run."
                   : rate.refusal;
    }
    std::lock_guard<std::mutex> lock(s.mtx);
    s.applyPreset(slot);
    return {};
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
    // A preamble pinned by this edit is held against what the configured
    // mode needs. A carrier that cannot be framed at all, with
    // or without the pin, is not this edit's doing.
    if (f1.profile_long_syms != f0.profile_long_syms) {
        const std::string pin = frameProfileNote(o1, f1).problem;
        if (!pin.empty()) return pin;
    }
    return {};
}

} // namespace gw
