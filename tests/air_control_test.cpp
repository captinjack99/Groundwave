/**
 * @file air_control_test.cpp
 * @brief The link-control message (air_control.hpp): its bytes on the air, its
 *        refusals, its place in the packet queue, and the superframe it names.
 */
#include "air_control.hpp"
#include "air_frame.hpp"
#include "air_stream.hpp"
#include "link_modes.hpp"
#include "ofdm.hpp"

#include <algorithm>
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
    check(pz.pushService(data, sizeof data), "queued");
    check(pz.queuedBytes() == 8, "8 bytes on the air");
    uint8_t air[8] = {};
    uint16_t pointer = 0;
    check(pz.fillContainer(nullptr, 0, pointer) == 0 && pointer == kLinkNoPointer && pz.queuedBytes() == 8,
          "an empty container takes nothing");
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

// -------------------------------------------------------------------------
// The service slot
// -------------------------------------------------------------------------
std::vector<uint8_t> bytesOf(size_t n, uint8_t v) { return std::vector<uint8_t>(n, v); }

// Fill containers of `size` data bytes until the queue is empty, into `dz`.
void sendAll(LinkPacketizer& pz, LinkDepacketizer& dz, size_t size, uint8_t& seq, uint64_t superframe) {
    std::vector<uint8_t> c(size);
    uint16_t ptr = 0;
    while (!pz.empty()) {
        pz.fillContainer(c.data(), c.size(), ptr);
        dz.onContainer(c.data(), c.size(), ptr, seq++ & 31, superframe);
    }
}

std::vector<uint8_t> firstBytes(LinkDepacketizer& dz) {
    std::vector<uint8_t> v;
    LinkPacket p;
    while (dz.pop(p)) v.push_back(p.data[0]);
    return v;
}

void testSlot() {
    std::printf("[the service slot]\n");
    const std::vector<uint8_t> a = bytesOf(30, 1), b = bytesOf(5, 2), m1 = bytesOf(4, 11), m2 = bytesOf(4, 12);
    std::vector<uint8_t> c(10);
    uint16_t ptr = 0;
    {   // It waits for the packet in progress, then goes ahead of the queue; a newer one replaces it.
        LinkPacketizer pz;
        LinkDepacketizer dz;
        pz.push(1, a.data(), a.size());
        pz.push(2, b.data(), b.size());
        pz.fillContainer(c.data(), c.size(), ptr);
        dz.onContainer(c.data(), c.size(), ptr, 0);
        check(pz.pushService(m1.data(), m1.size()) && pz.pushService(m2.data(), m2.size()), "queued twice");
        check(pz.serviceWaiting() && pz.serviceBytes() == 8 && pz.queuedPackets() == 3 &&
              pz.queuedBytes() == 24 + 9 + 8, "one message waits");
        check(!pz.pushService(m1.data(), 0) && pz.serviceBytes() == 8, "length 0 refused");
        uint8_t seq = 1;
        sendAll(pz, dz, c.size(), seq, 0);
        check(firstBytes(dz) == std::vector<uint8_t>({1, 12, 2}), "after the packet in progress, ahead of the queue");
        check(!pz.serviceWaiting() && pz.serviceBytes() == 0 && pz.queuedBytes() == 0, "all sent");
    }
    {   // A message already started is finished; the newer one follows it.
        LinkPacketizer pz;
        LinkDepacketizer dz;
        pz.push(2, b.data(), b.size());
        const std::vector<uint8_t> long1 = bytesOf(20, 21);
        pz.pushService(long1.data(), long1.size());
        pz.fillContainer(c.data(), c.size(), ptr);
        dz.onContainer(c.data(), c.size(), ptr, 0);
        check(!pz.serviceWaiting() && pz.serviceBytes() == 14, "the message has started");
        pz.pushService(m2.data(), m2.size());
        check(pz.serviceBytes() == 22, "one started, one waiting");
        pz.clearService();
        check(pz.serviceBytes() == 14 && !pz.serviceWaiting(), "clearService drops only the waiting one");
        pz.pushService(m1.data(), m1.size());
        uint8_t seq = 1;
        sendAll(pz, dz, c.size(), seq, 0);
        check(firstBytes(dz) == std::vector<uint8_t>({21, 11, 2}), "started, newer, queued packet");
    }
    {   // A header never straddles: one byte left is padding and the message stays in the slot.
        LinkPacketizer pz;
        pz.push(2, b.data(), b.size());          // 9 bytes of a 10-byte container
        pz.pushService(m1.data(), m1.size());
        pz.fillContainer(c.data(), c.size(), ptr);
        LinkPacketizer two;
        two.push(2, b.data(), b.size());
        two.fillContainer(c.data(), c.size(), ptr);
        two.pushService(m1.data(), m1.size());
        check(c[9] == 0 && two.serviceWaiting(), "the message waits for the next container");
        two.clear();
        check(two.empty() && two.serviceBytes() == 0, "clear empties the slot");
    }
}

// The superframe of a packet, and stream 7 by its own call.
void testDepacketizer() {
    std::printf("[superframe on a packet, and service messages apart]\n");
    const std::vector<uint8_t> a = bytesOf(12, 1), m = bytesOf(4, 9), u = bytesOf(3, 7);
    for (bool apart : {false, true}) {
        LinkPacketizer pz;
        LinkDepacketizer dz;
        dz.keepServiceApart(apart);
        dz.reset();                                   // the setting survives
        pz.push(1, a.data(), a.size());
        pz.pushService(m.data(), m.size());
        pz.push(7, u.data(), u.size());
        std::vector<uint8_t> c(10);
        uint16_t ptr = 0;
        uint8_t seq = 0;
        for (uint64_t sf = 40; !pz.empty(); ++sf) {
            pz.fillContainer(c.data(), c.size(), ptr);
            dz.onContainer(c.data(), c.size(), ptr, seq++, sf);
        }
        LinkPacket p;
        std::vector<std::pair<uint8_t, uint64_t>> got, svc;
        while (dz.pop(p)) got.emplace_back(p.data[0], p.superframe);
        while (dz.popService(p)) svc.emplace_back(p.data[0], p.superframe);
        // The message leaves first (nothing was in progress): 8 bytes of
        // container 40, where packet a's header takes the other 2.
        using V = std::vector<std::pair<uint8_t, uint64_t>>;
        if (apart) {
            check(svc == V({{9, 40}, {7, 42}}) && got == V({{1, 40}}), "stream 7 apart, with its superframe");
            check(dz.stats().service_packets == 2 && dz.stats().packets == 1, "counted apart");
        } else {
            check(svc.empty() && got == V({{9, 40}, {1, 40}, {7, 42}}), "by default stream 7 comes out of pop()");
        }
        std::printf("  apart %d: %zu packets, %zu service\n", int(apart), got.size(), svc.size());
    }
}

// -------------------------------------------------------------------------
// With the stream encoder and decoder
// -------------------------------------------------------------------------
struct Plan { const char* name; AirPlan plan; };

std::vector<Plan> plans() {
    OFDMParams fft64;  fft64.fft_size = 64;  fft64.sample_rate = 12000; fft64.cp_samples = 8;
    OFDMParams def;
    return {{"FFT 64", airPlanFromOfdm(fft64)}, {"default", airPlanFromOfdm(def)}};
}

AirStreamConfig cfgOf(const AirPlan& plan, uint8_t mode) {
    AirStreamConfig c;
    c.plan = plan;
    c.mode = mode;
    c.preamble_restarts = false;
    return c;
}

// The second half of vector 15: a message whose header lies in the last
// codeword of superframe 1 names superframe 1 + wraps; one codeword later it
// names one superframe more.
void testTargetAtSuperframeEnd() {
    std::printf("[vector 15: the target from a header in the last codeword of a superframe]\n");
    const AirPlan plan = plans()[0].plan;
    const uint8_t mode = 48;
    const AirFrame fr = airFrame(plan);
    const AirModeInfo mi = airModeInfo(mode);
    const AirPeriod per = airPeriod(mi, airRestart(fr, 0, false, 1).N);
    const uint64_t units = per.F + (per.tail == AirTail::Shortened ? 1 : 0);
    const size_t B = static_cast<size_t>(mi.B_full);
    const size_t last = per.tail == AirTail::Shortened ? static_cast<size_t>(per.B_sh) : B;

    // `off`: where in the last container the message's header would start.
    struct Row { size_t off; uint64_t Z; };
    const Row rows[] = {{0, 1}, {last - 2, 1}, {last - 1, 2}};
    for (const Row& row : rows) {
        const std::string tag = "header at byte " + std::to_string(row.off) + " of the last codeword";
        AirStreamEncoder enc(cfgOf(plan, mode));
        AirStreamDecoder dec(cfgOf(plan, mode));
        LinkPacketizer tx;
        LinkDepacketizer rx;
        rx.keepServiceApart(true);
        enc.start(0, 0);
        std::vector<ComplexSample> cells(static_cast<size_t>(fr.cells_per_frame));
        std::vector<float> var(cells.size(), 0.01f);
        bool queued = false, told = false;
        uint64_t big_at = 0;
        for (uint64_t A = 0; A < 3 * kAirSuperframeFrames; ++A) {
            const uint64_t done = enc.stats().containers;
            // A long packet from the start of a container of superframe 1 that
            // ends `off` bytes into its last one.
            if (!queued && done >= units + units - 20 && done < 2 * units - 1) {
                const size_t on_air = static_cast<size_t>(2 * units - 1 - done) * B + row.off;
                const std::vector<uint8_t> big = bytesOf(on_air - 4, 1);
                queued = tx.push(1, big.data(), big.size());
                big_at = A;
                check(queued, tag + ": long packet queued");
            } else if (queued && !told && A > big_at && tx.queuedBytes() > 0) {
                AirLinkControl msg;
                msg.pending = true;
                msg.wraps = 1;
                msg.word = 0x5A;
                uint8_t d[kAirLinkControlBytes];
                airLinkControlPack(msg, d);
                told = tx.pushService(d, sizeof d);
            }
            const uint32_t f = static_cast<uint32_t>(A % kAirSuperframeFrames);
            check(enc.emitFrame(A / kAirSuperframeFrames, f, tx, cells.data()), "emit");
            dec.feedFrame(A / kAirSuperframeFrames, f, cells.data(), var.data(), rx);
        }
        LinkPacket p;
        AirLinkControl got;
        check(told && rx.popService(p), tag + ": the message arrived");
        check(airLinkControlParse(p.data.data(), p.data.size(), got) == AirControlStatus::Ok, tag + ": parsed");
        check(p.superframe == row.Z, tag + ": header superframe " + std::to_string(p.superframe));
        check(airLinkControlTarget(p.superframe, got) == row.Z + 1, tag + ": target");
        LinkPacket q;
        check(rx.pop(q) && q.superframe == 1, tag + ": the long packet's header is in superframe 1");
        std::printf("  %-42s superframe %llu, target %llu\n", tag.c_str(), static_cast<unsigned long long>(p.superframe),
                    static_cast<unsigned long long>(airLinkControlTarget(p.superframe, got)));
    }
}

// nextFramePayloadBytes(src) is the frame's container room less exactly what
// the service message takes of it.
void testRoomWhileWaiting() {
    std::printf("[the frame's room while a message waits]\n");
    struct Row { size_t plan; uint8_t mode; size_t user; };
    const Row rows[] = {{0, 48, 1}, {0, 48, 40}, {0, 12, 9}, {1, 48, 700}, {1, 12, 5}, {1, 8, 2047}, {0, 48, 0}};
    for (const Row& row : rows) {
        const Plan P = plans()[row.plan];
        const std::string tag = std::string(P.name) + " mode " + std::to_string(row.mode) + ", packets of " +
                                std::to_string(row.user);
        AirStreamEncoder enc(cfgOf(P.plan, row.mode));
        LinkPacketizer tx;
        enc.start(0, 0);
        std::vector<ComplexSample> cells(static_cast<size_t>(enc.frame().cells_per_frame));
        const std::vector<uint8_t> user = bytesOf(row.user, 3), msg = bytesOf(33, 4);
        uint64_t wrong = 0, shared = 0, total = 0;
        for (uint64_t A = 0; A < 4 * kAirSuperframeFrames; ++A) {
            while (row.user && tx.queuedBytes() < 20000) tx.push(1, user.data(), user.size());
            if (A % 3 == 0) tx.pushService(msg.data(), A % 2 ? msg.size() : 4);
            const size_t raw = enc.nextFramePayloadBytes();
            const size_t room = enc.nextFramePayloadBytes(tx);
            const size_t svc = tx.serviceBytes();
            const AirStreamEncoderStats was = enc.stats();
            enc.emitFrame(A / kAirSuperframeFrames, static_cast<uint32_t>(A % kAirSuperframeFrames), tx, cells.data());
            const AirStreamEncoderStats& now = enc.stats();
            const uint64_t data = now.container_bytes - was.container_bytes -
                                  (now.containers - was.containers) * kLinkContainerOverhead;
            const size_t taken = svc - tx.serviceBytes();
            if (raw != data || room != data - taken) ++wrong;
            if (taken) ++shared;
            total += taken;
        }
        check(wrong == 0, tag + ": " + std::to_string(wrong) + " frames with another room");
        check(shared > 0, tag + ": the message took room in some frames");
        std::printf("  %-44s frames with service bytes %llu, service bytes %llu\n", tag.c_str(),
                    static_cast<unsigned long long>(shared), static_cast<unsigned long long>(total));
    }
}

} // namespace

int main() {
    testVector15();
    testRefusals();
    testSlot();
    testDepacketizer();
    testTargetAtSuperframeEnd();
    testRoomWhileWaiting();
    if (g_failures == 0) std::printf("air_control_test: all checks passed\n");
    else std::printf("air_control_test: %d check(s) FAILED\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
