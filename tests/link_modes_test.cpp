/**
 * @file link_modes_test.cpp
 * @brief The parts of the link layer that do not depend on a frame format
 *        (link_modes.hpp): the mode table, the scrambler, packets and
 *        containers, the packet CRC-16, the codeword bit-permutation selector,
 *        the depacketizer limits, the preamble length rule, and the offset
 *        hypotheses the acquisition threshold counts.
 */
#include "link_modes.hpp"

#include "air_codeword.hpp"
#include "carrier_link.hpp"
#include "ofdm.hpp"
#include "snr_calculator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <utility>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
void check(bool ok, const char* what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what); }
}

struct Rng {
    std::mt19937 gen;
    explicit Rng(uint32_t s) : gen(s) {}
    uint32_t u32() { return static_cast<uint32_t>(gen()); }
};

bool isLowRateIndex(unsigned i) {
    return i >= kLinkModeLowRateFrom && i < kLinkModeLowRateFrom + kLinkModeLowRateCount;
}

int findMode(Modulation m, FECRate r, uint8_t repeat) {
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const LinkMode* lm = linkMode(static_cast<uint8_t>(i));
        if (lm && lm->mod == m && lm->rate == r && lm->repeat == repeat) return static_cast<int>(i);
    }
    return -1;
}

std::vector<LinkPacket> drain(LinkDepacketizer& d) {
    std::vector<LinkPacket> v;
    LinkPacket p;
    while (d.pop(p)) v.push_back(std::move(p));
    return v;
}

// Decoded packets must equal pushed ones at strictly increasing indices.
// On success `idx` holds those indices.
bool matchInOrder(const std::vector<LinkPacket>& dec, const std::vector<LinkPacket>& pushed,
                  std::vector<size_t>& idx) {
    idx.clear();
    size_t from = 0;
    for (const auto& d : dec) {
        size_t i = from;
        while (i < pushed.size() && !(pushed[i].stream == d.stream && pushed[i].data == d.data)) ++i;
        if (i == pushed.size()) return false;
        idx.push_back(i);
        from = i + 1;
    }
    return true;
}

// =========================================================================
// 1. Mode table, scrambler, packets, and containers
// =========================================================================
void testModeTable() {
    std::printf("=== 1: mode table, scrambler, packets, containers ===\n");
    size_t defined = 0;
    for (unsigned i = 0; i < 256; ++i) {
        const LinkMode* m = linkMode(static_cast<uint8_t>(i));
        const bool layered = i >= kLinkModeLayeredFrom && i < kLinkModeCapacity;
        const bool want = i < kLinkModeStandardCount || isLowRateIndex(i) || layered;
        check((m != nullptr) == want, "mode is defined exactly for 0..43, 48..51, and 52..63");
        if (m) {
            ++defined;
            check(m->hierarchy == (layered ? (i % 2 ? 1 : 2) : 0), "hierarchy is the ratio of a layered mode, else 0");
        }
    }
    check(defined == kLinkModeDefinedCount, "defined count matches kLinkModeDefinedCount");
    for (unsigned i = kLinkModeStandardCount; i < kLinkModeLowRateFrom; ++i)
        check(linkMode(static_cast<uint8_t>(i)) == nullptr, "unassigned index 44..47 is undefined");
    {
        const uint8_t base[6][2] = {{49, 49}, {51, 51}, {8, 51}, {10, 8}, {10, 10}, {11, 10}};
        const float hp[12] = {-1.02f, -0.01f, 0.25f, 1.41f, 3.59f, 5.26f, 6.55f, 8.84f, 6.55f, 8.84f, 7.58f, 10.34f};
        const float lp[12] = {8.2f, 5.4f, 9.4f, 6.5f, 9.4f, 6.5f, 12.4f, 9.4f, 14.8f, 11.9f, 14.8f, 11.9f};
        bool rows = true;
        for (unsigned j = 0; j < 12; ++j) {
            const uint8_t i = static_cast<uint8_t>(52 + j);
            const LinkMode* m = linkMode(i);
            rows = rows && m && m->hp_mode == base[j / 2][0] && m->lp_mode == base[j / 2][1] &&
                   m->mod == Modulation::QAM16 && m->rate == linkMode(m->hp_mode)->rate &&
                   linkModeLossPointDb(i) == hp[j] && linkModeLpLossPointDb(i) == lp[j] &&
                   linkModeRefHeaderCopies(i) == linkModeRefHeaderCopies(m->hp_mode);
        }
        check(rows, "the layered rows: base modes, loss points of both layers, header copies");
        check(std::isnan(linkModeLpLossPointDb(10)), "a uniform mode has no weak loss point");
        check(linkModeIndex(Modulation::QAM16, FECRate::Rate_1_2) == 12, "a layered entry is not found by modulation and rate");
    }
    {
        // The four LowRate entries: BPSK and QPSK, 1/4 then 1/3, no outer code, repeat 1.
        const FECRate rr[4] = {FECRate::Rate_1_4, FECRate::Rate_1_4, FECRate::Rate_1_3, FECRate::Rate_1_3};
        const Modulation mm[4] = {Modulation::BPSK, Modulation::QPSK, Modulation::BPSK, Modulation::QPSK};
        for (unsigned j = 0; j < 4; ++j) {
            const LinkMode* m = linkMode(static_cast<uint8_t>(kLinkModeLowRateFrom + j));
            check(m && m->rate == rr[j] && m->mod == mm[j] && m->repeat == 1 && !m->rs_outer &&
                  m->construction == LDPCConstruction::LowRate && m->block == LDPCBlockSize::Short,
                  "LowRate entry layout");
        }
    }
    check(findMode(Modulation::BPSK, FECRate::Rate_1_2, 2) >= 0 &&
          findMode(Modulation::BPSK, FECRate::Rate_1_2, 4) >= 0 &&
          findMode(Modulation::QPSK, FECRate::Rate_1_2, 2) >= 0 &&
          findMode(Modulation::QPSK, FECRate::Rate_1_2, 4) >= 0, "repeat modes present");
    check(findMode(Modulation::QAM4096, FECRate::Rate_9_10, 1) >= 0, "4096-QAM 9/10 present");
    check(findMode(Modulation::QAM16, FECRate::Rate_2_3, 1) >= 0, "16-QAM 2/3 present");
    std::printf("  %zu modes defined, table id %u\n", defined, kLinkModeTableId);

    // Scrambler is self-inverse and seeds are nonzero.
    {
        std::vector<uint8_t> a(300), b;
        for (size_t i = 0; i < a.size(); ++i) a[i] = static_cast<uint8_t>(i * 7);
        b = a;
        linkScramble(b.data(), b.size(), 17, 5);
        check(b != a, "scrambler changes the data");
        linkScramble(b.data(), b.size(), 17, 5);
        check(b == a, "scrambler is self-inverse");
        bool nz = true;
        for (unsigned c = 0; c < 64; ++c)
            for (unsigned i = 0; i < 400; ++i) nz = nz && linkScramblerSeed(static_cast<uint8_t>(c), static_cast<uint16_t>(i)) != 0;
        check(nz, "scrambler seed is never zero");
    }
    // Packet layer: a header never straddles containers.
    {
        LinkPacketizer pz;
        std::vector<uint8_t> d1(5, 0xA1), d2(30, 0xB2), d3(5, 0xC3);
        pz.push(1, d1.data(), d1.size());   // 9 bytes on air (header, data, CRC-16): leaves one byte in a 10-byte container
        pz.push(2, d2.data(), d2.size());
        pz.push(7, d3.data(), d3.size());
        LinkDepacketizer dz;
        uint8_t seq = 0;
        std::vector<std::vector<uint8_t>> conts;
        while (!pz.empty()) {
            std::vector<uint8_t> c(10);
            uint16_t ptr = 0;
            pz.fillContainer(c.data(), c.size(), ptr);
            if (conts.empty()) check(ptr == 0 && c[9] == 0, "one-byte tail is a pad byte");
            else if (conts.size() == 1) check(ptr == 0, "header starts the next container");
            dz.onContainer(c.data(), c.size(), ptr, seq++);
            conts.push_back(c);
        }
        const auto got = drain(dz);
        check(got.size() == 3 && got[0].data == d1 && got[1].data == d2 && got[2].data == d3 &&
              got[0].stream == 1 && got[1].stream == 2 && got[2].stream == 7,
              "packet layer: three packets, one spanning several containers");
        check(!pz.push(8, d1.data(), 1) && !pz.push(0, d1.data(), 0) &&
              !pz.push(0, d1.data(), 2048), "push refuses stream 8, length 0, length 2048");
    }
    // Container seal and open, including a corrupted byte.
    {
        std::vector<uint8_t> c(50, 0x11);
        linkContainerSeal(c.data(), c.size(), 0x2A5, 19);
        uint16_t ptr = 0; uint8_t seq = 0;
        check(linkContainerOpen(c.data(), c.size(), ptr, seq) && ptr == 0x2A5 && seq == 19,
              "container header round trip");
        c[20] ^= 1;
        check(!linkContainerOpen(c.data(), c.size(), ptr, seq), "container CRC catches a flipped bit");
    }
}

// =========================================================================
// 2. Packet CRC-16 and the 32-container splice
// =========================================================================
uint16_t refCrc16(const uint8_t* d, size_t len) {   // independent CRC-16/CCITT-FALSE
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        c = static_cast<uint16_t>(c ^ (d[i] << 8));
        for (int b = 0; b < 8; ++b) c = static_cast<uint16_t>((c & 0x8000) ? (c << 1) ^ 0x1021 : (c << 1));
    }
    return c;
}

void testPacketCrc() {
    std::printf("=== 2: packet CRC-16 and the 32-container splice ===\n");
    {
        const char* kat = "123456789";
        check(refCrc16(reinterpret_cast<const uint8_t*>(kat), 9) == 0x29B1,
              "reference CRC-16/CCITT-FALSE known answer 0x29B1");
    }
    // Wire format: header, data, CRC-16 big-endian over header and data.
    {
        LinkPacketizer pz;
        const uint8_t d[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
        pz.push(5, d, 9);
        check(pz.queuedBytes() == 9 + 2 + kLinkPacketCrcBytes, "queuedBytes counts header, data and CRC");
        std::vector<uint8_t> c(20);
        uint16_t ptr = 0;
        const size_t taken = pz.fillContainer(c.data(), c.size(), ptr);
        const uint16_t crc = refCrc16(c.data(), 2 + 9);
        check(taken == 13 && ptr == 0 && c[0] == (5 << 5) && c[1] == (9 << 2) &&
              c[11] == (crc >> 8) && c[12] == (crc & 0xFF) && c[13] == 0,
              "packet on the wire: header, 9 data bytes, CRC-16, then padding");
        LinkDepacketizer dz;
        dz.onContainer(c.data(), c.size(), ptr, 0);
        const auto got = drain(dz);
        check(got.size() == 1 && got[0].stream == 5 && got[0].data.size() == 9 &&
              dz.stats().packet_crc_failures == 0, "packet with a good CRC is delivered");
        // The same container with a flipped data byte (container CRC not involved here).
        std::vector<uint8_t> bad = c;
        bad[6] ^= 0x10;
        LinkDepacketizer dz2;
        dz2.onContainer(bad.data(), bad.size(), ptr, 0);
        check(drain(dz2).empty() && dz2.stats().packet_crc_failures == 1,
              "a corrupted packet is dropped and counted");
    }
    // The splice. 20-byte containers, packets of 4 data bytes (8 on air): the
    // layout repeats every two containers, so after an unreported loss of
    // exactly 32 containers the sequence number matches and the tail of an old
    // packet is completed with the wrong bytes.
    {
        const size_t D = 20, N = 40;
        LinkPacketizer pz;
        std::vector<LinkPacket> pushed;
        for (unsigned i = 0; i < 4 * N; ++i) {
            LinkPacket pk;
            pk.stream = static_cast<uint8_t>(i % 8);
            pk.data = {static_cast<uint8_t>(i), static_cast<uint8_t>(i * 7 + 1),
                       static_cast<uint8_t>(i * 13 + 5), static_cast<uint8_t>(0xA0 ^ i)};
            pz.push(pk.stream, pk.data.data(), pk.data.size());
            pushed.push_back(pk);
        }
        LinkDepacketizer dz;
        for (size_t c = 0; c < N; ++c) {
            std::vector<uint8_t> buf(D);
            uint16_t ptr = 0;
            pz.fillContainer(buf.data(), buf.size(), ptr);
            const bool gone = (c >= 1 && c <= 32);   // exactly 32 containers, not reported
            if (!gone) dz.onContainer(buf.data(), buf.size(), ptr, static_cast<uint8_t>(c & 31));
        }
        const auto got = drain(dz);
        std::vector<size_t> idx;
        check(!got.empty() && matchInOrder(got, pushed, idx),
              "after an unreported loss of 32 containers every delivered packet is an original");
        check(dz.stats().packet_crc_failures >= 1,
              "the spliced packet reached the CRC and was rejected");
        check(dz.stats().seq_gaps == 0, "the sequence number did not see the loss (32 = 0 mod 32)");
        std::printf("  %zu packets delivered, %llu CRC failures, %llu bad containers\n", got.size(),
                    static_cast<unsigned long long>(dz.stats().packet_crc_failures),
                    static_cast<unsigned long long>(dz.stats().bad_containers));
    }
}

// =========================================================================
// 3. Bit-permutation selector (LinkMode::bit_perm)
// =========================================================================
void testBitPerm() {
    std::printf("=== 3: bit-permutation selector ===\n");
    // The seven modes on which the BitInterleaver order measured better.
    bool table_as_measured = true;
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const bool old_order = (i == 26 || i == 29 || i == 38 || i == 39 ||
                                i == 41 || i == 42 || i == 43);
        if (const LinkMode* m = linkMode(static_cast<uint8_t>(i)))
            table_as_measured = table_as_measured && m->bit_perm == (old_order ? 1 : 0);
    }
    check(table_as_measured,
          "bit_perm is 1 on modes 26, 29, 38, 39, 41, 42, 43 and 0 on every other mode");
    const uint8_t modes[2] = {static_cast<uint8_t>(findMode(Modulation::QAM16, FECRate::Rate_1_2, 1)),
                              kLinkModeLowRateFrom};
    for (uint8_t mi : modes) {
        Rng rng(0x7001u + mi);
        constexpr size_t kWords = 3;
        std::vector<std::vector<uint8_t>> conts(kWords);
        std::vector<ComplexBuf> tx[2];
        for (int sel = 0; sel < 2; ++sel) {
            // The codec reads the selector when it is built.
            linkTestOverrideBitPerm(mi, sel);
            AirCodewordCodec codec(mi);
            const AirCwShape s = codec.shape(0);
            for (size_t w = 0; w < kWords; ++w) {
                if (conts[w].empty()) {
                    conts[w].resize(static_cast<size_t>(s.container_bytes));
                    for (auto& b : conts[w]) b = static_cast<uint8_t>(rng.u32());
                    linkContainerSeal(conts[w].data(), conts[w].size(), 0, static_cast<uint8_t>(w));
                }
                ComplexBuf cells(static_cast<size_t>(s.cells));
                check(codec.encode(s, conts[w].data(), 4, static_cast<uint16_t>(w), cells.data()), "encode");
                tx[sel].push_back(std::move(cells));
            }
        }
        check(tx[0] != tx[1], "selector 1 sends a different bit order than selector 0");
        // arms: TX selector / RX selector = 0/0, 1/1, 1/0
        const int txs[3] = {0, 1, 1}, rxs[3] = {0, 1, 0};
        for (int arm = 0; arm < 3; ++arm) {
            linkTestOverrideBitPerm(mi, rxs[arm]);
            AirCodewordCodec codec(mi);
            const AirCwShape s = codec.shape(0);
            size_t ok = 0;
            for (size_t w = 0; w < kWords; ++w) {
                const ComplexBuf& cells = tx[txs[arm]][w];
                const std::vector<float> nv(cells.size(), 0.01f);
                std::vector<uint8_t> out(static_cast<size_t>(s.container_bytes));
                const AirCwDecodeResult r = codec.decode(s, cells.data(), nv.data(), nullptr, nullptr, 0, 4,
                                                         static_cast<uint16_t>(w), out.data());
                uint16_t ptr = 0; uint8_t seq = 0;
                if (r.outer_ok && linkContainerOpen(out.data(), out.size(), ptr, seq) && out == conts[w]) ++ok;
            }
            std::printf("  mode %u: tx selector %d, rx selector %d: %zu / %zu codewords\n", mi,
                        txs[arm], rxs[arm], ok, kWords);
            if (arm < 2) check(ok == kWords, "round trip with matching selectors");
            else         check(ok == 0, "mismatched selectors do not decode");
        }
        linkTestOverrideBitPerm(mi, -1);
    }
}

// =========================================================================
// 4. Depacketizer: the pending-packet cap and onStreamBreak
// =========================================================================
void testDepacketizerLimits() {
    std::printf("=== 4: depacketizer cap and stream break ===\n");
    const size_t D = 64;
    auto packetWithId = [](uint32_t id, size_t len, uint8_t fill) {
        LinkPacket p;
        p.stream = static_cast<uint8_t>(id % 7);
        p.data.assign(len, fill);
        std::memcpy(p.data.data(), &id, 4);
        return p;
    };
    auto idOf = [](const LinkPacket& p) { uint32_t id = 0; std::memcpy(&id, p.data.data(), 4); return id; };
    // The cap. N packets of 4 data bytes (8 on the wire, 8 per container),
    // fed without a single pop().
    {
        const size_t N = kLinkMaxPendingPackets + 100;
        LinkPacketizer pz;
        for (uint32_t i = 0; i < N; ++i) { const LinkPacket p = packetWithId(i, 4, 0); pz.push(p.stream, p.data.data(), p.data.size()); }
        LinkDepacketizer dz;
        size_t c = 0, max_avail = 0;
        while (!pz.empty()) {
            std::vector<uint8_t> buf(D);
            uint16_t ptr = 0;
            pz.fillContainer(buf.data(), buf.size(), ptr);
            dz.onContainer(buf.data(), buf.size(), ptr, static_cast<uint8_t>(c++ & 31));
            max_avail = std::max(max_avail, dz.available());
        }
        std::printf("  %zu packets fed unread: %zu waiting (cap %zu), %llu dropped, %llu counted\n", N, dz.available(),
                    kLinkMaxPendingPackets, static_cast<unsigned long long>(dz.stats().packets_dropped_full),
                    static_cast<unsigned long long>(dz.stats().packets));
        check(max_avail == kLinkMaxPendingPackets && dz.available() == kLinkMaxPendingPackets,
              "no more than kLinkMaxPendingPackets wait for pop()");
        check(dz.stats().packets_dropped_full == N - kLinkMaxPendingPackets,
              "packets_dropped_full counts every packet over the cap");
        check(dz.stats().packets == N, "stats().packets still counts every complete packet");
        const auto got = drain(dz);
        bool consecutive = got.size() == kLinkMaxPendingPackets;
        for (size_t i = 0; i < got.size(); ++i)
            if (idOf(got[i]) != N - kLinkMaxPendingPackets + i) { consecutive = false; break; }
        check(consecutive, "the oldest packets were dropped: the newest kLinkMaxPendingPackets come out in order");
        // A consumer that keeps popping loses nothing.
        LinkPacketizer pz2;
        for (uint32_t i = 0; i < N; ++i) { const LinkPacket p = packetWithId(i, 4, 0); pz2.push(p.stream, p.data.data(), p.data.size()); }
        LinkDepacketizer dz2;
        size_t popped = 0; c = 0;
        while (!pz2.empty()) {
            std::vector<uint8_t> buf(D);
            uint16_t ptr = 0;
            pz2.fillContainer(buf.data(), buf.size(), ptr);
            dz2.onContainer(buf.data(), buf.size(), ptr, static_cast<uint8_t>(c++ & 31));
            LinkPacket p;
            while (dz2.pop(p)) ++popped;
        }
        check(popped == N && dz2.stats().packets_dropped_full == 0, "a consumer that pops loses nothing to the cap");
    }
    // onStreamBreak. A is 100 data bytes (104 on the wire), B and C are 10
    // (14 each): container 0 holds the first 64 bytes of A, container 1 the
    // last 40 of A, all of B and the first 10 bytes of C, container 2 the rest of C.
    {
        auto build = [&](std::vector<std::vector<uint8_t>>& cs, std::vector<uint16_t>& ptrs) {
            LinkPacketizer pz;
            for (uint32_t i = 0; i < 3; ++i) {
                const LinkPacket p = packetWithId(i, i == 0 ? 100 : 10, static_cast<uint8_t>(0x30 + i));
                pz.push(p.stream, p.data.data(), p.data.size());
            }
            for (int k = 0; k < 3; ++k) {
                cs.emplace_back(D);
                ptrs.push_back(0);
                pz.fillContainer(cs.back().data(), D, ptrs.back());
            }
        };
        std::vector<std::vector<uint8_t>> cs; std::vector<uint16_t> ptrs;
        build(cs, ptrs);
        LinkDepacketizer brk;
        brk.onContainer(cs[0].data(), D, ptrs[0], 0);
        brk.onStreamBreak();
        brk.onContainer(cs[1].data(), D, ptrs[1], 1);
        brk.onContainer(cs[2].data(), D, ptrs[2], 2);
        const auto got = drain(brk);
        std::printf("  stream break: %zu packets, %llu partials dropped, %llu containers lost, %llu seq gaps\n", got.size(),
                    static_cast<unsigned long long>(brk.stats().partials_dropped),
                    static_cast<unsigned long long>(brk.stats().containers_lost),
                    static_cast<unsigned long long>(brk.stats().seq_gaps));
        check(got.size() == 2 && idOf(got[0]) == 1 && idOf(got[1]) == 2 && got[0].data.size() == 10,
              "after onStreamBreak the packet cut by the break is gone and the packets that follow arrive intact");
        check(brk.stats().partials_dropped == 1, "the partial packet is counted as dropped");
        check(brk.stats().containers_lost == 0 && brk.stats().seq_gaps == 0,
              "onStreamBreak counts no container as lost (the frame counter reports those)");
        // The same stream with onLost(1) counts the container.
        LinkDepacketizer lost;
        lost.onContainer(cs[0].data(), D, ptrs[0], 0);
        lost.onLost(1);
        check(lost.stats().containers_lost == 1, "onLost counts the container (the difference onStreamBreak is for)");
        // A break with no partial packet drops nothing.
        LinkDepacketizer idle;
        idle.onStreamBreak();
        check(idle.stats().partials_dropped == 0 && idle.available() == 0, "a break with nothing in flight drops nothing");
    }
}

// =========================================================================
// 5. Preamble long symbols: the rule, and the loss points it reads.
void testPreambleLongSyms() {
    std::printf("=== 5: preamble long symbols ===\n");
    const int qpsk_half = linkModeFor(Modulation::QPSK, FECRate::Rate_1_2);
    const int qam64_23  = linkModeFor(Modulation::QAM64, FECRate::Rate_2_3);
    check(qpsk_half >= 0 && qam64_23 >= 0, "the modes the loss points name exist");
    check(std::fabs(linkModeLossPointDb(0) - (-6.30f)) < 1e-6f, "loss point of mode 0 is -6.30");
    check(std::fabs(linkModeLossPointDb(48) - (-4.37f)) < 1e-6f, "loss point of mode 48 is -4.37");
    check(std::fabs(linkModeLossPointDb(static_cast<uint8_t>(qpsk_half)) - 2.38f) < 1e-6f, "loss point of QPSK 1/2 is 2.38");
    check(std::fabs(linkModeLossPointDb(static_cast<uint8_t>(qam64_23)) - 14.93f) < 1e-6f, "loss point of 64-QAM 2/3 is 14.93");
    check(std::isnan(linkModeLossPointDb(47)) && std::isnan(linkModeLossPointDb(44)), "an undefined mode has no loss point");
    bool all_finite = true;
    for (unsigned m = 0; m < kLinkModeCapacity; ++m)
        if (linkMode(static_cast<uint8_t>(m)) && !std::isfinite(linkModeLossPointDb(static_cast<uint8_t>(m)))) all_finite = false;
    check(all_finite, "every defined mode has a finite loss point");
    // Less robust modes never get a longer preamble than the more robust ones
    // of the same family.
    check(linkModeLossPointDb(48) > linkModeLossPointDb(0), "mode 48 loss point above mode 0");

    struct Row { uint8_t mode; size_t n; unsigned want; };
    const Row rows[] = {
        {48, 45, 5}, {48, 97, 3}, {48, 64, 4}, {48, 197, 2}, {0, 45, 8},
        {static_cast<uint8_t>(qpsk_half), 45, 2}, {static_cast<uint8_t>(qpsk_half), 64, 2},
        {0, 64, 6},       // the SSB plan at mode 0: 6 (design table)
        {0, 1, 0},        // one data carrier: 16 long symbols cannot be acquired (was 16)
        {static_cast<uint8_t>(qam64_23), 45, 2},
        // The acquisition minimum (K x n >= 2 ln(4 K H / 1e-6), H = 89 offset
        // hypotheses of the default accept range) over the loss-point rule.
        // Old values were the rule alone (2 for QPSK 1/2); the minimum used
        // ln(4 K / 1e-9) before it followed the search (9 on 6 carriers).
        {static_cast<uint8_t>(qpsk_half), 19, 3},   // old 2
        {static_cast<uint8_t>(qpsk_half), 10, 5},   // old 2
        {static_cast<uint8_t>(qpsk_half), 6, 8},    // old 2, then 9
        {48, 19, 12},                               // the rule is already above the minimum
    };
    for (const Row& r : rows) {
        char b[96];
        std::snprintf(b, sizeof b, "linkPreambleLongSymsFor(%u, %zu) = %u", static_cast<unsigned>(r.mode), r.n, r.want);
        check(linkPreambleLongSymsFor(r.mode, r.n) == r.want, b);
    }
    {
        // The minimum is the smallest K the acquisition check accepts, and the
        // rule never returns less. The check is the search's own threshold:
        // ln(4 K H / 1e-6) with H = 89 (accept range 16 plus the guard 6, half
        // subcarrier steps), twice over for the half of the statistic that is
        // left at 0 dB.
        check(preambleSearchHypotheses(kLinkDefaultAcceptRangeSubcarriers + kSearchGuardSubcarriers) == 89 &&
                  kAcquirePfaA == 1e-6,
              "the minimum's hypotheses and false-alarm probability are the search's");
        bool ok = true;
        for (size_t n = 1; n <= 300; ++n) {
            const unsigned m = linkPreambleMinLongSyms(n);
            if (m != 0) {
                ok = ok && m >= 2 && m * n >= 2.0 * std::log(4.0 * m * 89.0 / 1e-6) &&
                     (m == 2 || (m - 1) * n < 2.0 * std::log(4.0 * (m - 1) * 89.0 / 1e-6));
                ok = ok && linkPreambleLongSymsFor(48, n) >= m && linkPreambleLongSymsFor(48, n) <= 16;
            } else {
                ok = ok && linkPreambleLongSymsFor(48, n) == 0;
            }
        }
        check(ok, "linkPreambleMinLongSyms is the smallest K passing the acquisition check, 1 to 300 carriers");
        check(linkPreambleMinLongSyms(18) == 0 || linkPreambleMinLongSyms(18) > 2, "18 carriers need more than two");
        check(linkPreambleMinLongSyms(21) == 2 && linkPreambleMinLongSyms(20) == 3, "two long symbols need 21 data carriers (23 under the old 1e-9 threshold)");
        // A wider accept range has more hypotheses and needs a longer block.
        check(linkPreambleMinLongSyms(21, 100.0) > 2 && linkPreambleMinLongSyms(21, 0.0) == 2, "the minimum grows with the accept range");
    }
    check(linkPreambleLongSymsFor(48, 0) == 2, "no data carriers gives 2");
    check(linkPreambleLongSymsFor(47, 45) == 2, "an undefined floor mode gives 2");

}

// =========================================================================
// 6. The offset hypotheses of the acquisition threshold: the search, the preamble
// length rule, and the plan validation count the same grid.
void testSearchHypothesesAgree() {
    std::printf("=== 6: search hypotheses: one count for the search, the K rule, and the validation ===\n");
    OFDMParams fft64; fft64.fft_size = 64; fft64.sample_rate = 12000; fft64.cp_samples = 8;
    OFDMParams fft128; fft128.fft_size = 128; fft128.sample_rate = 24000;
    OFDMParams ssb; ssb.fft_size = 256; ssb.sample_rate = 8000;
    CarrierRun ssb_run; ssb_run.first_freq = -38; ssb_run.count = 77;
    ssb.explicit_runs = {ssb_run};
    OFDMParams big; big.fft_size = 4096; big.sample_rate = 192000;
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz", fft64}, {"FFT 128 at 24 kHz", fft128}, {"SSB FFT 256 at 8 kHz", ssb},
                     {"default FFT 256 at 48 kHz", OFDMParams{}}, {"FFT 4096 at 192 kHz", big} };
    const double range = kLinkDefaultAcceptRangeSubcarriers + kSearchGuardSubcarriers;
    for (const P& p : ps) {
        const SubcarrierAllocation al = computeAllocation(p.o);
        const size_t nd = al.dataCount();
        const size_t h_old = preambleSearchHypotheses(range);
        const size_t h_new = preambleSearchHypothesesFor(p.o, range);
        const unsigned k_old = linkPreambleMinLongSyms(nd);
        const unsigned k_new = linkPreambleMinLongSyms(p.o);
        const unsigned kp_old = linkPreambleLongSymsFor(48, nd);
        const unsigned kp_new = linkPreambleLongSymsFor(48, p.o);
        const unsigned kk = std::max(2u, k_new);
        const double thr_old = preambleSearchThresholdA(kp_old, h_old, kAcquirePfaA);
        const double thr_new = preambleSearchThresholdA(kp_new, h_new, kAcquirePfaA);
        std::printf("  %s: %zu data carriers, H %zu -> %zu, minimum K %u -> %u, K at mode 48 %u -> %u, "
                    "threshold of the K used %.2f -> %.2f, half the noiseless statistic %.1f -> %.1f\n",
                    p.name, nd, h_old, h_new, k_old, k_new, kp_old, kp_new, thr_old, thr_new,
                    0.5 * kp_old * static_cast<double>(nd), 0.5 * kp_new * static_cast<double>(nd));
        PreambleSearch search(p.o, kk, range);
        check(search.hypotheses() == h_new, "the search's grid is preambleSearchHypothesesFor");
        check(search.thresholdA(kAcquirePfaA) == preambleSearchThresholdA(kk, h_new, kAcquirePfaA),
              "the search's threshold uses that count");
        if (k_new != 0) {
            // The rule's K clears the threshold the search applies, and one fewer does not.
            check(static_cast<double>(k_new) * static_cast<double>(nd) >= 2.0 * search.thresholdA(kAcquirePfaA),
                  "the minimum K clears twice the search's own threshold");
            if (k_new > 2) {
                PreambleSearch fewer(p.o, k_new - 1u, range);
                check(static_cast<double>(k_new - 1u) * static_cast<double>(nd) < 2.0 * fewer.thresholdA(kAcquirePfaA),
                      "one long symbol fewer than the minimum does not");
            }
            // The validation of a plan agrees: the minimum is accepted, one fewer is refused.
            CarrierLinkConfig cfg = makeCarrierLinkConfig(p.o, CarrierModes{{48}});
            cfg.air.preamble_long_syms = static_cast<uint8_t>(std::max(2u, k_new));
            check(validateCarrierLinkConfig(cfg).find("cannot be acquired") == std::string::npos,
                  "the validation accepts the preamble the rule gives as the minimum");
            if (k_new > 2) {
                cfg.air.preamble_long_syms = static_cast<uint8_t>(k_new - 1u);
                check(validateCarrierLinkConfig(cfg).find("cannot be acquired") != std::string::npos,
                      "the validation refuses one long symbol fewer than the minimum");
            }
        }
    }
    // A narrow plan whose data carriers put the minimum K between the two counts.
    size_t differ = 0, tried = 0;
    unsigned example_count = 0;
    for (int count = 14; count <= 60; ++count) {
        OFDMParams o; o.fft_size = 256; o.sample_rate = 8000;
        CarrierRun run; run.first_freq = -count / 2; run.count = static_cast<size_t>(count);
        o.explicit_runs = {run};
        size_t nd = 0;
        try { nd = computeAllocation(o).dataCount(); } catch (const std::exception&) { continue; }
        ++tried;
        if (linkPreambleMinLongSyms(nd) != linkPreambleMinLongSyms(o)) { ++differ; if (!example_count) example_count = static_cast<unsigned>(count); }
    }
    std::printf("  narrow plans (FFT 256, 14 to 60 carriers): the minimum K differs between the n_data count and the plan count on %zu of %zu\n",
                differ, tried);
    check(differ > 0, "on some narrow plan the plain count and the plan's count give different minimum K");
}


// =========================================================================
// 7. The preamble of a set of declared modes is that of its lowest loss point
// =========================================================================
void testFloorOrdering() {
    std::printf("=== 7: preamble length across declared modes ===\n");
    std::vector<uint8_t> modes;
    for (unsigned i = 0; i < kLinkModeCapacity; ++i)
        if (linkMode(static_cast<uint8_t>(i))) modes.push_back(static_cast<uint8_t>(i));
    // The required Es/N0 and the loss point rank some pairs differently, so the
    // floor of a set cannot be picked by the required Es/N0.
    size_t inverted = 0;
    for (size_t a = 0; a < modes.size(); ++a)
        for (size_t b = a + 1; b < modes.size(); ++b) {
            const LinkMode& la = *linkMode(modes[a]);
            const LinkMode& lb = *linkMode(modes[b]);
            const double ra = linkModeRequiredEsN0Db(la.mod, la.rate, la.repeat);
            const double rb = linkModeRequiredEsN0Db(lb.mod, lb.rate, lb.repeat);
            const double pa = linkModeLossPointDb(modes[a]), pb = linkModeLossPointDb(modes[b]);
            if ((ra < rb && pa > pb) || (rb < ra && pb > pa)) ++inverted;
        }
    std::printf("  %zu pairs of defined modes rank differently by required Es/N0 and by loss point\n", inverted);
    check(inverted > 0, "the two tables still disagree somewhere (this test is about that)");

    OFDMParams fft64; fft64.fft_size = 64; fft64.sample_rate = 12000; fft64.cp_samples = 8;
    OFDMParams fft128; fft128.fft_size = 128; fft128.sample_rate = 24000;
    OFDMParams ssb; ssb.fft_size = 256; ssb.sample_rate = 8000;
    CarrierRun ssb_run; ssb_run.first_freq = -38; ssb_run.count = 77;
    ssb.explicit_runs = {ssb_run};
    struct P { const char* name; OFDMParams o; };
    const P ps[] = { {"FFT 64 at 12 kHz", fft64}, {"FFT 128 at 24 kHz", fft128}, {"SSB FFT 256 at 8 kHz", ssb},
                     {"default FFT 256 at 48 kHz", OFDMParams{}} };
    for (const P& p : ps) {
        std::vector<unsigned> K;
        for (uint8_t m : modes) K.push_back(linkPreambleLongSymsFor(m, p.o));
        size_t bad = 0;
        for (size_t a = 0; a < modes.size(); ++a)
            for (size_t b = 0; b < modes.size(); ++b)
                if (linkModeLossPointDb(modes[a]) <= linkModeLossPointDb(modes[b]) && K[a] != 0 && K[a] < K[b]) ++bad;
        std::printf("  %s: %zu ordered pairs where the lower loss point gets the shorter preamble\n", p.name, bad);
        check(bad == 0, "a mode with a lower or equal loss point never gets a shorter preamble");
    }
    OFDMParams o = fft64;
    check(linkModeLossPointDb(51) < linkModeLossPointDb(5) &&
          linkPreambleLongSymsFor(51, o) >= linkPreambleLongSymsFor(5, o),
          "modes 5 and 51: the preamble of mode 51 covers both");
}

} // namespace

int main() {
    const auto t0 = std::chrono::steady_clock::now();
    testModeTable();
    testPacketCrc();
    testBitPerm();
    testDepacketizerLimits();
    testPreambleLongSyms();
    testSearchHypothesesAgree();
    testFloorOrdering();
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("link_modes_test: %s (%d failed checks, %.1f s)\n",
                g_failures ? "FAILED" : "PASSED", g_failures, secs);
    return g_failures ? 1 : 0;
}
