#pragma once
// packet_role.hpp
// What an audio packet is to its stream, and the flag sequence that numbers
// Mid and Side packets in a layered mode.

#include <cstdint>

namespace gw {

/** What a packet of an audio stream carries. In a uniform mode the two flag
 *  bits of the packet header hold this value (3 is refused). */
enum class PacketRole : uint8_t {
    Ordinary = 0,   ///< a whole program: mono, or Opus stereo
    Mid      = 1,   ///< (L + R) / 2
    Side     = 2    ///< (L - R) / 2
};

/** A Side packet of exactly 1 byte is a marker and never goes to an Opus
 *  decoder, to which it would be a loss. Any other value is refused. */
inline constexpr uint8_t kCarrierSideSilent  = 0x00;   ///< the Side of this frame is silent
inline constexpr uint8_t kCarrierSideNotSent = 0x01;   ///< it would have come too late

/** In a layered mode the flag bits of pair packet `n` are entry n mod 64, the
 *  same in both layers. Any three entries in a row (cyclic) occur once, so three
 *  packets in a row give n mod 64. Four zeros in a row never occur: a stream
 *  whose flags stay 0 is not a pair. */
inline constexpr uint8_t kPairFlagSequence[64] = {
    0,0,0,1,0,0,2,0,0,3,0,1,1,0,1,2,0,1,3,0,2,1,0,2,2,0,2,3,0,3,1,0,
    3,2,0,3,3,1,1,1,2,1,1,3,1,2,2,1,2,3,1,3,2,1,3,3,2,2,2,3,2,3,3,3};

} // namespace gw
