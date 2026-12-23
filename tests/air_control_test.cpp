/**
 * @file air_control_test.cpp
 * @brief The link-control message (air_control.hpp): its bytes on the air, its
 *        refusals, its place in the packet queue, and the superframe it names.
 */
#include "air_control.hpp"
#include "link_frame.hpp"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

// Counter 5, pending, 1 wrap remaining, pilot word 0x5A: header (stream 7,
// length 4), the data, and the CRC-16 (CCITT, start 0xFFFF).
void testVector15() {
    std::printf("[vector 15: the message on the air]\n");
    AirLinkControl msg;
    msg.counter = 5;
    msg.pending = true;
    msg.wraps = 1;
    msg.word = 0x5A;
    uint8_t data[kAirLinkControlBytes] = {};
    check(airLinkControlPack(msg, data), "packed");
    LinkPacketizer pz;
    check(pz.push(7, data, sizeof data), "queued");
    check(pz.queuedBytes() == 8, "8 bytes on the air");
    uint8_t air[8] = {};
    uint16_t pointer = 0;
    check(pz.fillContainer(air, sizeof air, pointer) == 8 && pointer == 0, "taken whole");
    const uint8_t want[8] = {0xE0, 0x10, 0x01, 0x58, 0x01, 0x5A, 0xC8, 0x27};
    check(std::memcmp(air, want, sizeof want) == 0, "the 8 bytes on the air");
    for (uint8_t b : air) std::printf(" %02X", b);
    std::printf("\n");

    AirLinkControl got;
    check(airLinkControlParse(want + 2, 4, got) == AirControlStatus::Ok, "parsed");
    check(got.counter == 5 && got.pending && got.wraps == 1 && got.word == 0x5A, "the fields back");
    check(airLinkControlTarget(41, got) == 42, "the target is the header's superframe plus the wraps");
}

void testRefusals() {
    std::printf("[refusals]\n");
    const uint8_t good[5] = {0x01, 0x58, 0x01, 0x5A, 0x00};
    AirLinkControl got;
    got.counter = 9;
    for (size_t len : {size_t(0), size_t(1), size_t(3), size_t(5)})
        check(airLinkControlParse(good, len, got) == AirControlStatus::BadLength,
              "length " + std::to_string(len) + " refused");
    check(airLinkControlParse(nullptr, 4, got) == AirControlStatus::BadLength, "no data refused");
    for (int type : {0x00, 0x02, 0x81, 0xFF}) {
        uint8_t d[4] = {static_cast<uint8_t>(type), 0x58, 0x01, 0x5A};
        check(airLinkControlParse(d, 4, got) == AirControlStatus::UnknownType,
              "type " + std::to_string(type) + " refused");
    }
    const uint8_t no_wraps[4] = {0x01, 0x58, 0x00, 0x5A};
    check(airLinkControlParse(no_wraps, 4, got) == AirControlStatus::BadField, "pending with no wraps refused");
    check(got.counter == 9 && !got.pending, "a refusal writes nothing");

    // The reserved bits are ignored, and so are bytes 2 and 3 without a change.
    const uint8_t reserved[4] = {0x01, 0xAF, 0x02, 0x30};
    check(airLinkControlParse(reserved, 4, got) == AirControlStatus::Ok && got.counter == 10 &&
          got.pending && got.wraps == 2 && got.word == 0x30, "reserved bits ignored");
    const uint8_t idle[4] = {0x01, 0x37, 0x09, 0x44};
    check(airLinkControlParse(idle, 4, got) == AirControlStatus::Ok && got.counter == 3 &&
          !got.pending && got.wraps == 0 && got.word == 0, "no change pending");

    uint8_t out[4] = {0xEE, 0xEE, 0xEE, 0xEE};
    AirLinkControl m;
    m.counter = 16;
    check(!airLinkControlPack(m, out), "counter 16 refused");
    m.counter = 0; m.pending = true;
    check(!airLinkControlPack(m, out), "pending with no wraps not packed");
    m.pending = false; m.wraps = 1;
    check(!airLinkControlPack(m, out), "wraps without a change refused");
    m.wraps = 0; m.word = 1;
    check(!airLinkControlPack(m, out), "a word without a change refused");
    check(out[0] == 0xEE && out[3] == 0xEE, "a refused message writes nothing");
    m.word = 0; m.counter = 15;
    check(airLinkControlPack(m, out) && out[0] == 0x01 && out[1] == 0xF0 && out[2] == 0 && out[3] == 0,
          "counter 15, nothing pending");
}

} // namespace

int main() {
    testVector15();
    testRefusals();
    if (g_failures == 0) std::printf("air_control_test: all checks passed\n");
    else std::printf("air_control_test: %d check(s) FAILED\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
