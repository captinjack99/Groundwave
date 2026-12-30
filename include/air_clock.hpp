/**
 * @file air_clock.hpp
 * @brief The transmitter's frame clock: which superframe and frame a clock time
 *        falls on, so that a transmitter that restarts carries the counter it
 *        would have had if it had never stopped.
 *
 * Time is UTC since the Unix epoch, from the system clock, so it survives a
 * software restart and a reboot with no state file. The air is cut into slots
 * of one preamble and the P_pre frames behind it, all counted from the epoch.
 * A transmitter starts on a slot, because a preamble is sent only before a
 * frame with f mod P_pre = 0.
 */
#pragma once

#include "air_frame.hpp"

#include <cstdint>

namespace gw {

/** A frame's place on the air. */
struct AirTxPosition {
    uint64_t superframe = 0;
    uint32_t frame = 0;       ///< the frame counter, 0 .. kAirSuperframeFrames - 1
};

/** The position of the first slot that starts at or after `unix_ns`.
 *
 *  With fs the sample rate of `plan`, the time in samples is
 *  T = sec x fs + floor(ns_part x fs / 1e9); a slot is P_pre x S x Ls samples
 *  of frames plus the padded preamble of K long symbols, (3 + K) Ls samples;
 *  slot = ceil(T / slot samples); and with m = 64 / P_pre slots a superframe,
 *  superframe = floor(slot / m) and frame = (slot mod m) x P_pre. All in
 *  64-bit integers. That is the full cadence.
 *
 *  With a beacon a superframe is 64 frames and one preamble, without preambles
 *  64 frames. A start is still at a frame with f mod P_pre = 0, and its own
 *  preamble goes on the air right before the time that frame has on the clock.
 *
 *  Throws std::invalid_argument for a frame that is not accepted, a plan with
 *  no sample rate, P_pre that is not a power of two dividing 64, and a time
 *  whose sample count does not fit 64 bits. */
AirTxPosition airPositionAt(const AirPlan& plan, const AirFrame& frame, uint32_t K, uint32_t P_pre,
                            uint64_t unix_ns, AirPreambles preambles = AirPreambles::Cadence);

/** The system clock as nanoseconds since the Unix epoch, UTC. */
uint64_t airClockNowNs();

}  // namespace gw
