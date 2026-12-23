/**
 * @file air_status.hpp
 * @brief When a locked listener is told "Signal found, too weak" instead of the
 *        mode: a rule over the payload result of each frame. No signal is
 *        touched; the only state is the line shown and two sums.
 *
 * Each frame is a success (a codeword decoded), a failure (at least one was
 * tried and none decoded), or skipped (none was tried; codewords lost to a gap
 * were not tried). A skipped frame changes nothing.
 *
 * Two one-sided cumulative sums, each step weighted by w = min(1, T / 1 s) for
 * a frame of T seconds, so the limit means the same time on every plan:
 *   mode shown   C_e = max(0, C_e + w l), l(failure) = ln(0.95 / 0.65),
 *                l(success) = ln(0.05 / 0.35); "too weak" from C_e >= 5
 *   too weak     C_l = max(0, C_l + w l), l(success) = ln(0.60 / 0.25),
 *                l(failure) = ln(0.40 / 0.75); the mode again from C_l >= 5
 * Both sums are 0 after every change of the line. No hold time is applied.
 */
#pragma once

#include "air_stream.hpp"

namespace gw {

/** The limit both sums are held against. */
inline constexpr double kAirStatusThreshold = 5.0;

/** A frame this long or longer, in seconds, counts with full weight. */
inline constexpr double kAirStatusFullWeightSeconds = 1.0;

/** The payload result of one frame. */
enum class AirPayloadResult { Skipped, Success, Failure };

/** The result of the frame that `report` describes, from the codewords that
 *  decoded and failed. Lost codewords do not count. */
AirPayloadResult airPayloadResult(const AirStreamFrameReport& report);

class AirStatusRule {
public:
    /** `frame_seconds` is the duration of one frame of the plan, more than 0
     *  (throws std::invalid_argument otherwise). */
    explicit AirStatusRule(double frame_seconds);

    /** Take the next frame's result. True when the line changed with it. */
    bool feed(AirPayloadResult result);

    /** Show the mode and start both sums again. Call at every lock, and when
     *  the mode text changes while the mode is shown. */
    void reset();

    /** True while "Signal found, too weak" is to be shown. */
    bool tooWeak() const { return too_weak_; }

    /** The sum now running: C_e while the mode is shown, C_l while "too weak"
     *  is shown. The other sum is 0. */
    double sum() const { return sum_; }

private:
    double weight_;
    double sum_ = 0.0;
    bool   too_weak_ = false;
};

} // namespace gw
