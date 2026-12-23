/**
 * @file air_control.cpp
 * @brief The link-control message (air_control.hpp).
 */
#include "air_control.hpp"

namespace gw {

bool airLinkControlPack(const AirLinkControl& msg, uint8_t (&out)[kAirLinkControlBytes]) {
    if (msg.counter > 15) return false;
    if (msg.pending ? msg.wraps == 0 : (msg.wraps != 0 || msg.word != 0)) return false;
    out[0] = kAirLinkControlType;
    out[1] = static_cast<uint8_t>((msg.counter << 4) | (msg.pending ? 0x08 : 0x00));
    out[2] = msg.wraps;
    out[3] = msg.word;
    return true;
}

AirControlStatus airLinkControlParse(const uint8_t* data, size_t len, AirLinkControl& out) {
    if (!data || len == 0) return AirControlStatus::BadLength;
    if (data[0] != kAirLinkControlType) return AirControlStatus::UnknownType;
    if (len != kAirLinkControlBytes) return AirControlStatus::BadLength;
    AirLinkControl m;
    m.counter = static_cast<uint8_t>(data[1] >> 4);
    m.pending = (data[1] & 0x08) != 0;
    if (m.pending) {
        if (data[2] == 0) return AirControlStatus::BadField;
        m.wraps = data[2];
        m.word = data[3];
    }
    out = m;
    return AirControlStatus::Ok;
}

} // namespace gw
