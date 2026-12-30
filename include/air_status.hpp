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
 * Both sums are 0 after every change of the line.
 *
 * A lock lost while the mode is shown takes the line away at once. A lock lost
 * while "too weak" is shown leaves that line up for kAirStatusHoldSeconds, so
 * that a fading signal does not swap it with "Searching..." at every lock. The
 * first frame that decodes ends the hold, and so does its running out.
 */
#pragma once

#include "air_stream.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace gw {

/** The limit both sums are held against. */
inline constexpr double kAirStatusThreshold = 5.0;

/** A frame this long or longer, in seconds, counts with full weight. */
inline constexpr double kAirStatusFullWeightSeconds = 1.0;

/** How long "too weak" outlives the lock it was shown on. */
inline constexpr double kAirStatusHoldSeconds = 15.0;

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

    /** Show the mode, drop any hold, and start both sums again. Call when
     *  the mode text changes while the mode is shown. */
    void reset();

    /** A new lock: as reset(), except that a held line stays until a frame of
     *  this lock decodes. */
    void lock();

    /** The lock is lost. */
    void lockLost();

    /** `seconds` of signal have passed without a lock. */
    void unlocked(double seconds);

    /** True while "Signal found, too weak" is to be shown. */
    bool tooWeak() const { return too_weak_; }

    /** The sum now running: C_e while the mode is shown, C_l while "too weak"
     *  is shown. The other sum is 0. */
    double sum() const { return sum_; }

private:
    double weight_;
    double sum_ = 0.0;
    bool   too_weak_ = false;
    bool   held_ = false;       ///< "too weak" outlived a lock and no frame has decoded since
    double hold_left_ = 0.0;    ///< seconds of it left without a lock
};

/**
 * When a listener who has the program is told "stereo too weak": a rule over
 * the weak layer's codewords while the strong layer is locked. Codewords lost
 * to a gap were not tried and do not count.
 *
 *   shown    when fewer than half of the codewords of the last 2 s decoded
 *   cleared  when at least 9 in 10 of the last 8 s decoded
 *
 * Nothing is shown before 2 s of the layered mode have been heard. The limit to
 * clear follows from the few codewords 2 s hold: 14 on the narrowest plan. With
 * independent losses at a steady rate, and at the worst rate, one limit of a half
 * both ways changes 2,700 times an hour there, 9 in 10 of 2 s 200 times, and 9
 * in 10 of 8 s 28 times (at 20 % loss), and 1.6 times with 30 codewords in 2 s.
 */
inline constexpr double kAirStereoShowSeconds  = 2.0;
inline constexpr double kAirStereoClearSeconds = 8.0;

class AirStereoRule {
public:
    /** Take the weak layer's result of the next frame, `seconds` long. True
     *  when tooWeak() changed with it. */
    bool feed(double seconds, const AirStreamFrameReport& weak);

    /** Clear the state and forget what was heard: at a lock, when it is lost,
     *  and at every change of the mode. */
    void reset();

    bool tooWeak() const { return too_weak_; }

private:
    struct Heard { double seconds = 0.0; uint32_t tried = 0, decoded = 0; };
    /** Frames held: 8 s of the shortest frame, 0.1 s, fit. */
    static constexpr size_t kHeld = 96;
    bool over(double seconds, uint64_t& tried, uint64_t& decoded) const;

    std::array<Heard, kHeld> heard_{};
    size_t n_ = 0, at_ = 0;
    bool   too_weak_ = false;
};

} // namespace gw
