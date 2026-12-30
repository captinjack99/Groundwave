/**
 * @file air_control.hpp
 * @brief The link-control message of the broadcast stream: the configuration
 *        counter, and the announcement of a mode change.
 *
 * It travels as a packet on the service stream (kLinkServiceStream), 4 data
 * bytes, 8 bytes on the air with its packet header and CRC-16:
 *
 *   byte 0        message type, 0x01
 *   byte 1        7..4 configuration counter, 3 change pending, 2..0 zero
 *                 (ignored on receipt)
 *   byte 2        superframe wraps remaining, 1 to 255 when pending, else 0
 *   byte 3        the new pilot word when pending, else 0
 *
 * A pending change takes effect at the first cell of superframe Z + wraps,
 * where Z is the superframe of the codeword that holds the first byte of the
 * message's packet header (LinkPacket::superframe).
 */
#pragma once

#include <cstddef>
#include <cstdint>

namespace gw {

inline constexpr uint8_t kAirLinkControlType = 0x01;
inline constexpr size_t  kAirLinkControlBytes = 4;

struct AirLinkControl {
    uint8_t counter = 0;      ///< configuration counter, 0 to 15
    bool    pending = false;  ///< a change is announced
    uint8_t wraps = 0;        ///< superframe wraps remaining; 0 unless pending
    uint8_t word = 0;         ///< the new pilot word; 0 unless pending
};

enum class AirControlStatus {
    Ok,
    UnknownType,   ///< another kind of service message
    BadLength,     ///< a link-control message is exactly kAirLinkControlBytes long
    BadField,      ///< a pending change with no wraps remaining
};

/** Write the message's data bytes. False (nothing written) for a counter above
 *  15, a pending change with 0 wraps, or wraps or a word without one. */
bool airLinkControlPack(const AirLinkControl& msg, uint8_t (&out)[kAirLinkControlBytes]);

/** Read the data bytes of a service packet. `out` is written only on Ok. */
AirControlStatus airLinkControlParse(const uint8_t* data, size_t len, AirLinkControl& out);

/** The superframe a pending change takes effect in, `Z_header` being the
 *  superframe of the message's packet header. */
inline uint64_t airLinkControlTarget(uint64_t Z_header, const AirLinkControl& msg) {
    return Z_header + msg.wraps;
}

} // namespace gw
