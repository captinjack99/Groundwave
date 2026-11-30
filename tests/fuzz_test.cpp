/**
 * @file fuzz_test.cpp
 * @brief Malformed-input fuzz suite (#25).
 *
 * Hammers the modem's input-parsing surfaces with degenerate / hostile inputs
 * and asserts the universal property: "no crash, no UB, returns an error or an
 * empty/clamped-but-sane result — never NaN/garbage and never an out-of-bounds
 * read." These are the parsers a corrupt config file, a malformed over-the-air
 * frame, or a glitched audio buffer would actually feed at runtime.
 *
 * Surfaces covered:
 *   1. deserializeConfig (config_json.hpp): degenerate fft_size, modulation,
 *      sample_rate, fec_rate; empty / truncated / extra-key JSON; 100 000
 *      levels of nesting; degenerate PRESET slots. Asserts the validation
 *      block clamps the live params AND every valid preset slot to a
 *      buildable state, and that ComputedParams stays finite.
 *   2. FrameParser::parse (frame.hpp): a header that claims a huge packet
 *      count, packet sub-headers that overrun, and random bodies — each
 *      sealed with a CORRECT CRC, because the packet walk only runs when the
 *      CRC checks out. Asserts the parser's own bookkeeping: the packets it
 *      reports fit inside the payload region between header and CRC.
 *   3. RingBuffer (soundcard_modem.hpp): write capacity+1, read from empty.
 *   4. WAV loader (cli/wav_io.hpp): each hostile header is asserted against
 *      an exact expected outcome (rejected / accepted-clean /
 *      accepted-with-NaN) and, where accepted, an exact sample count.
 *
 * Run with:  ./fuzz_test
 * Exits non-zero if any assertion fails.
 */

#include "types.hpp"
#include "app_state.hpp"
#include "config_json.hpp"
#include "frame.hpp"
#include "soundcard_modem.hpp"
#include "wav_io.hpp"          // cli/ — added to this target's include path

#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_passed = 0;
int g_failed = 0;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) { ++g_passed; std::printf("  [PASS] %s\n", msg); }            \
        else      { ++g_failed; std::printf("  [FAIL] %s\n", msg); }            \
    } while (0)

// Every floating-point field of ComputedParams must be finite (no NaN/inf).
bool computedParamsFinite(const ComputedParams& c) {
    const float vals[] = {
        c.symbol_duration_ms, c.subcarrier_spacing_hz,
        c.gross_bitrate_bps, c.fec_coded_bitrate_bps, c.net_bitrate_bps,
        c.spectral_eff_bps_hz, c.signal_bandwidth_hz,
        c.cp_overhead_pct, c.pilot_overhead_pct, c.fec_overhead_pct,
        c.rs_overhead_pct,
    };
    for (float v : vals) if (!std::isfinite(v)) return false;
    return true;
}

// One (OFDMParams, FrameParams, ModemConfig) triple must be physically
// buildable: power-of-two FFT in range, nonzero sample rates, a pilot
// spacing the allocation can actually use.
bool paramsSane(const OFDMParams& o, const FrameParams& f, const ModemConfig& m) {
    if (o.fft_size < constants::MIN_FFT_SIZE ||
        o.fft_size > constants::MAX_FFT_SIZE) return false;
    if (popcount32(o.fft_size) != 1) return false;
    if (o.sample_rate == 0) return false;
    if (m.sample_rate == 0) return false;
    // computeAllocation() throws below 2 (spacing 1 leaves zero data
    // carriers, spacing 0 divides by zero), and that exception escapes the
    // TX path, so the validator has to clamp it.
    if (o.pilot_spacing < 2) return false;
    if (f.preamble_interval == 0) return false;
    return true;
}

// A loaded config must be self-consistent and physically buildable — the
// live params AND every preset slot marked valid, since a preset is applied
// wholesale to the engine the moment the user selects it.
bool appStateSane(const AppState& s) {
    if (!paramsSane(s.ofdm, s.frame, s.modem)) return false;
    if (s.active_preset_slot < -1 ||
        s.active_preset_slot >= static_cast<int>(NUM_PRESETS)) return false;
    // The wiring a load leaves behind must be able to run (or be the
    // defaults a refused load leaves alone).
    if (!routingProblem(s).empty()) return false;
    for (size_t i = 0; i < NUM_PRESETS; ++i) {
        if (!s.presets[i].valid) continue;
        if (!paramsSane(s.presets[i].ofdm, s.presets[i].frame,
                        s.presets[i].modem)) return false;
    }
    return true;
}

// =========================================================================
// 1. Config JSON fuzz
// =========================================================================
void test_config_fuzz() {
    std::printf("\n=== 1: deserializeConfig malformed-input fuzz ===\n");

    struct Case { const char* tag; std::string json; };
    std::vector<Case> cases = {
        { "fft_size=0",          R"({"version":2,"ofdm":{"fft_size":0}})" },
        { "fft_size=1 (non-pow2)", R"({"version":2,"ofdm":{"fft_size":1}})" },
        { "fft_size=300 (non-pow2)", R"({"version":2,"ofdm":{"fft_size":300}})" },
        { "modulation=999",      R"({"version":2,"ofdm":{"modulation":"999"}})" },
        { "modulation=garbage",  R"({"version":2,"ofdm":{"modulation":"ZZTOP"}})" },
        { "sample_rate=0",       R"({"version":2,"ofdm":{"sample_rate":0}})" },
        { "fec_rate=-1",         R"({"version":2,"frame":{"fec_rate":"-1"}})" },
        { "fec_rate=garbage",    R"({"version":2,"frame":{"fec_rate":"99/100"}})" },
        { "pilot_spacing=0",     R"({"version":2,"ofdm":{"pilot_spacing":0}})" },
        { "preamble_interval=0", R"({"version":2,"frame":{"preamble_interval":0}})" },
        { "active_preset=9999",  R"({"version":2,"active_preset":9999})" },
        { "hier.alpha=0",        R"({"version":2,"hier":{"enabled":true,"alpha":0}})" },
        { "all-zero ofdm",       R"({"version":2,"ofdm":{"fft_size":0,"sample_rate":0,"pilot_spacing":0,"guard_left":0,"guard_right":0}})" },
        { "empty string",        std::string() },
        { "empty object",        std::string("{}") },
        { "truncated object",    std::string(R"({"version":2,"ofdm":{"fft_size":256)") },
        { "truncated mid-string", std::string(R"({"version":2,"ofdm":{"modulation":"QPS)") },
        { "unknown extra keys",  R"({"version":2,"florp":42,"ofdm":{"fft_size":512,"wibble":true},"zzz":[1,2,3]})" },
        { "deeply nested junk",  R"({"version":2,"ofdm":{"fft_size":256},"extra":{"a":{"b":{"c":[1,2,3,{"d":true}]}}}})" },
        { "wrong version",       R"({"version":7})" },
        { "garbage non-json",    std::string("not json at all !!! {{{") },
        // A recursive-descent parser without a depth cap blows the stack
        // here (it faulted at ~4000 levels on a 1 MiB stack). 100 000 levels
        // is far past any legitimate config and past the parser's own
        // json_limits::MAX_DEPTH.
        { "deep nesting (1e5 [)",
          std::string(R"({"version":2,"a":)") + std::string(100000, '[') },
        { "deep nesting balanced",
          std::string(R"({"version":2,"a":)") + std::string(5000, '[') +
          std::string(5000, ']') + std::string("}") },
        // A preset slot is applied to the engine wholesale when the user
        // selects it, so a degenerate slot is as dangerous as degenerate
        // live params — and it used to reach the engine unvalidated.
        { "preset slot fft=0",
          R"({"version":2,"presets":[{"name":"bad","valid":true,)"
          R"("fft_size":0,"sample_rate":0,"pilot_spacing":0}]})" },
        { "preset slot fft=300",
          R"({"version":2,"presets":[{"name":"bad","valid":true,)"
          R"("fft_size":300,"pilot_spacing":1,"preamble_interval":0}]})" },
        { "preset slot fec=none",
          R"({"version":2,"presets":[{"name":"bad","valid":true,)"
          R"("fec_rate":"none","modulation":"ZZTOP"}]})" },
        // Version 4 route, pass-through, and calibration keys. Each must
        // either load into a state whose routing validates or be refused
        // with the state untouched; none may throw.
        // The automatic device rate marker: any type, with or without a rate.
        { "v4 automatic wrong type",
          R"({"version":4,"device":{"sample_rate":48000,"automatic":[1,{}]},"carriers":[{}]})" },
        { "v4 automatic without a rate",
          R"({"version":4,"device":{"automatic":true},"carriers":[{}]})" },
        { "v4 route wrong type",
          R"({"version":4,"carriers":[{"tx_route":7}]})" },
        { "v4 route garbage",
          R"j({"version":4,"carriers":[{"rx_route":"iq(0,0,0)"}]})j" },
        { "v4 route huge channel",
          R"j({"version":4,"carriers":[{"tx_route":"real(99999999999999999999)"}]})j" },
        { "v4 injection NaN text",
          R"({"version":4,"carriers":[{"injection_percent":"nan"}]})" },
        { "v4 injection huge",
          R"({"version":4,"carriers":[{"injection_percent":1e308}]})" },
        { "v4 counts one-sided",
          R"({"version":4,"carriers":[{}],"routing":{"capture_channels":8}})" },
        { "v4 counts negative",
          R"({"version":4,"carriers":[{}],"routing":{"capture_channels":-3,"playback_channels":-3}})" },
        { "v4 counts huge",
          R"({"version":4,"carriers":[{}],"routing":{"capture_channels":1e19,"playback_channels":1e19}})" },
        { "v4 pass-through not array",
          R"({"version":4,"carriers":[{}],"routing":{"capture_channels":2,"playback_channels":2,"pass_through":"x"}})" },
        { "v4 pass-through hostile entry",
          R"({"version":4,"carriers":[{}],"routing":{"capture_channels":2,"playback_channels":2,)"
          R"("pass_through":[{"capture":-1,"playback":1e30,"delay_samples":-1e30},null,[],7]}})" },
        { "v4 pass-through huge delay",
          R"({"version":4,"carriers":[{}],"routing":{"capture_channels":2,"playback_channels":2,)"
          R"("pass_through":[{"capture":0,"playback":1,"delay_samples":1e300}]}})" },
        { "v4 pass-through duplicates",
          R"({"version":4,"carriers":[{}],"routing":{"capture_channels":2,"playback_channels":2,)"
          R"("pass_through":[{"capture":0,"playback":1,"delay_samples":0},)"
          R"({"capture":0,"playback":1,"delay_samples":0}]}})" },
        { "v4 routing is a string",
          R"({"version":4,"carriers":[{}],"routing":"all of them"})" },
        { "v4 calibration hostile",
          R"({"version":4,"carriers":[{}],"calibration":{"pilot_hz":-1e300,"spectrum_check_s":1e300,)"
          R"("tone_level_dbfs_peak":"loud","full_scale_volts_peak":[]}})" },
        { "v4 calibration out of range",
          R"({"version":4,"carriers":[{}],"calibration":{"pilot_injection_percent":-9,"pilot_hz":0,)"
          R"("spectrum_check_s":0,"tone_level_dbfs_peak":99,"full_scale_volts_peak":1e6}})" },
        { "v4 iq routes on a real plan",
          R"j({"version":4,"carriers":[{"tx_route":"iq(0,1)","rx_route":"iq(0,1)"}],)j"
          R"("routing":{"capture_channels":2,"playback_channels":2}})" },
    };

    for (auto& c : cases) {
        // Start from defaults so a parse that returns false leaves a sane state.
        AppState state;            // default-constructed → already valid
        bool ret = false;
        // The contract: never throw, never crash, never HANG. (deserializeConfig
        // has a catch-all; the truncated-input cases below also guard against the
        // parser-hang DoS the #25 audit fixed in config_json.hpp.)
        try {
            ret = deserializeConfig(c.json, state);
        } catch (...) {
            ret = false;
        }
        // Whether the parse "succeeded" or not, the resulting AppState must be
        // sane (the validation block clamps), and ComputedParams must be finite.
        ComputedParams cp = state.computedParams();
        bool sane = appStateSane(state);
        bool finite = computedParamsFinite(cp);
        char label[160];
        std::snprintf(label, sizeof(label),
                      "%-22s ret=%d sane=%d finite_cp=%d (fft=%u sr=%u)",
                      c.tag, ret ? 1 : 0, sane ? 1 : 0, finite ? 1 : 0,
                      state.ofdm.fft_size, state.ofdm.sample_rate);
        CHECK(sane && finite, label);
        (void)ret;
    }

    // Round-trip: a successfully-loaded clamped config must re-serialize and
    // re-parse to an equally-sane state (idempotence of the validation clamp).
    {
        AppState s;
        deserializeConfig(R"({"version":2,"ofdm":{"fft_size":0,"sample_rate":0}})", s);
        std::string round = serializeConfig(s);
        AppState s2;
        bool ok = deserializeConfig(round, s2);
        CHECK(ok && appStateSane(s2) && computedParamsFinite(s2.computedParams()),
              "clamped config re-serializes + re-parses to a sane state");
    }
}

// =========================================================================
// 2. FrameParser::parse fuzz
//
// The packet walk in FrameParser::parse runs ONLY when the CRC checks out
// (src/frame.cpp), so a hostile frame with a zero or random CRC exercises
// none of it — which is what made the old "bounded" checks here vacuous.
// Every hostile frame below therefore carries a CORRECT CRC over its own
// (lying) body, so the walk really runs, and the assertion is the parser's
// own bookkeeping rather than a bound that cannot be violated.
// =========================================================================

// Append the sync word.
void putSync(ByteVec& b) {
    const uint64_t sync = constants::SYNC_PATTERN;
    for (size_t i = 0; i < constants::SYNC_BYTES; ++i)
        b.push_back(static_cast<uint8_t>(
            (sync >> (8 * (constants::SYNC_BYTES - 1 - i))) & 0xFF));
}

// Append a v2 header claiming `num_packets` packets.
void putHeader(ByteVec& b, uint8_t num_packets) {
    b.push_back(static_cast<uint8_t>((FRAME_HEADER_VERSION << 4) |
                                     (num_packets & 0x0F)));
    b.push_back(0); b.push_back(0); b.push_back(0); b.push_back(1); // frame no
    b.push_back(0x00);   // fec | mod
    b.push_back(0xFF);   // stream bitmap
    for (int i = 0; i < 5; ++i) b.push_back(0);  // reserved
}

// Seal a frame: CRC32 over everything after the sync word, appended big-endian.
// This is what turns a hostile buffer into one the packet walk will actually
// process.
void sealCrc(ByteVec& b) {
    const uint32_t crc = gw::crc32(b.data() + constants::SYNC_BYTES,
                                   b.size() - constants::SYNC_BYTES);
    b.push_back(static_cast<uint8_t>((crc >> 24) & 0xFF));
    b.push_back(static_cast<uint8_t>((crc >> 16) & 0xFF));
    b.push_back(static_cast<uint8_t>((crc >> 8)  & 0xFF));
    b.push_back(static_cast<uint8_t>( crc        & 0xFF));
}

/** The invariant every accepted parse must satisfy: the packets the parser
 *  reports are exactly a partition of the payload region it was given.
 *  Each packet consumed PACKET_HEADER_BYTES of sub-header plus its own
 *  payload, and the total cannot exceed the bytes between the frame header
 *  and the CRC. A parser that walks off the end of the buffer breaks this
 *  by construction — the vacuous `packets.size() <= buffer.size()` check
 *  this replaces could not. */
bool packetsWithinPayload(const ParsedFrame& pf, size_t frame_len) {
    const size_t fixed = constants::SYNC_BYTES + constants::HEADER_BYTES +
                         constants::CRC_BYTES;
    if (frame_len < fixed) return pf.packets.empty();
    const size_t payload_room = frame_len - fixed;
    size_t used = 0;
    for (const auto& p : pf.packets) {
        used += PACKET_HEADER_BYTES + p.data.size();
        if (used > payload_room) return false;
    }
    return pf.packets.size() <= pf.num_packets;
}

void test_frame_parser_fuzz() {
    std::printf("\n=== 2: FrameParser::parse malformed-input fuzz ===\n");

    // 0-byte and 1-byte buffers: must not read past the end, must return
    // false (no valid sync), and must not crash.
    {
        ByteVec empty;
        ParsedFrame pf;
        bool ok = FrameParser::parse(empty, pf);
        CHECK(!ok && !pf.valid, "0-byte buffer → parse fails, no UB");
    }
    {
        ByteVec one(1, 0xAB);
        ParsedFrame pf;
        bool ok = FrameParser::parse(one, pf);
        CHECK(!ok && !pf.valid, "1-byte buffer → parse fails, no UB");
    }

    // Buffers shorter than sync+header but starting with the sync word: the
    // parser must detect there isn't enough for a header and bail.
    {
        ByteVec b(constants::SYNC_BYTES, 0);
        uint64_t sync = constants::SYNC_PATTERN;
        for (size_t i = 0; i < constants::SYNC_BYTES; ++i)
            b[i] = static_cast<uint8_t>((sync >> (8 * (constants::SYNC_BYTES - 1 - i))) & 0xFF);
        ParsedFrame pf;
        bool ok = FrameParser::parse(b, pf);
        CHECK(!ok || !pf.valid, "sync-only buffer (no header) → no over-read");
    }

    // Control: a WELL-FORMED frame must parse, pass CRC, and expose its one
    // packet. Without this, every assertion below is satisfied by a parser
    // that rejects everything.
    {
        FrameBuilder fb(64);
        const uint8_t payload[10] = {1,2,3,4,5,6,7,8,9,10};
        fb.addPacket(3, payload, sizeof(payload));
        ByteVec good = fb.build(42, FECRate::Rate_1_2, Modulation::QPSK);
        ParsedFrame pf;
        bool ok = FrameParser::parse(good, pf);
        bool right = ok && pf.valid && pf.crc_ok && pf.version_ok &&
                     pf.packets.size() == 1 &&
                     pf.packets[0].stream_id == 3 &&
                     pf.packets[0].data.size() == sizeof(payload) &&
                     std::memcmp(pf.packets[0].data.data(), payload,
                                 sizeof(payload)) == 0 &&
                     packetsWithinPayload(pf, good.size());
        CHECK(right, "control: a well-formed frame parses and yields its packet");
    }

    // Valid-looking header that LIES: num_packets = 15 (the max the nibble
    // can hold) but only a few bytes of payload, and no packet sub-headers
    // that could account for them. Sealed with a correct CRC so the packet
    // walk really runs.
    {
        ByteVec b;
        putSync(b);
        putHeader(b, 15);
        // A tiny scrap of "payload" — far too little for 15 packets each with
        // a 3-byte sub-header. A non-clamping parser reads way past here.
        for (int i = 0; i < 4; ++i) b.push_back(0xAA);
        sealCrc(b);

        ParsedFrame pf;
        bool ok = false;
        try { ok = FrameParser::parse(b, pf); } catch (...) { ok = false; }
        bool bounded = packetsWithinPayload(pf, b.size());
        char label[176];
        std::snprintf(label, sizeof(label),
                      "lying header (num_packets=15, 4 payload bytes): ok=%d "
                      "crc_ok=%d packets=%zu within_payload=%d",
                      ok ? 1 : 0, pf.crc_ok ? 1 : 0, pf.packets.size(),
                      bounded ? 1 : 0);
        CHECK(ok && pf.crc_ok && bounded, label);
    }

    // A packet whose declared length overruns the buffer: the parser must
    // drop it, not assign 65 535 bytes out of a 25-byte frame.
    {
        ByteVec b;
        putSync(b);
        putHeader(b, 1);
        b.push_back(0x00);                    // stream_id
        b.push_back(0xFF); b.push_back(0xFF); // declared length 0xFFFF
        b.push_back(0x11); b.push_back(0x22); // two real payload bytes
        sealCrc(b);

        ParsedFrame pf;
        bool ok = false;
        try { ok = FrameParser::parse(b, pf); } catch (...) { ok = false; }
        bool bounded = packetsWithinPayload(pf, b.size());
        char label[176];
        std::snprintf(label, sizeof(label),
                      "packet length=0xFFFF, 2 real bytes: ok=%d crc_ok=%d "
                      "packets=%zu within_payload=%d",
                      ok ? 1 : 0, pf.crc_ok ? 1 : 0, pf.packets.size(),
                      bounded ? 1 : 0);
        // The over-long packet cannot be represented, so it must be dropped
        // outright — this is the assertion that fails the moment the
        // `off + plen > len - CRC_BYTES` guard in src/frame.cpp goes away.
        CHECK(ok && pf.crc_ok && pf.packets.empty() && bounded, label);
    }

    // Sub-header lengths that sum past the payload region: the first packet
    // fits, the second declares more than what is left. The parser must
    // deliver the first and drop the second.
    {
        ByteVec b;
        putSync(b);
        putHeader(b, 2);
        b.push_back(0x07);                    // packet 0: stream 7
        b.push_back(0x00); b.push_back(0x04); // length 4
        for (int i = 0; i < 4; ++i) b.push_back(static_cast<uint8_t>(0xC0 + i));
        b.push_back(0x08);                    // packet 1: stream 8
        b.push_back(0x10); b.push_back(0x00); // length 4096 — nothing like it left
        b.push_back(0x99);
        sealCrc(b);

        ParsedFrame pf;
        bool ok = false;
        try { ok = FrameParser::parse(b, pf); } catch (...) { ok = false; }
        bool first_right = pf.packets.size() == 1 &&
                           pf.packets[0].stream_id == 7 &&
                           pf.packets[0].data.size() == 4;
        char label[176];
        std::snprintf(label, sizeof(label),
                      "two packets, second overruns: ok=%d packets=%zu "
                      "first_ok=%d within_payload=%d",
                      ok ? 1 : 0, pf.packets.size(), first_right ? 1 : 0,
                      packetsWithinPayload(pf, b.size()) ? 1 : 0);
        CHECK(ok && pf.crc_ok && first_right &&
              packetsWithinPayload(pf, b.size()), label);
    }

    // A large random body after the sync word, resealed with a correct CRC on
    // every iteration so the walk runs against genuinely arbitrary lengths.
    {
        uint32_t lcg = 0xDEADBEEFu;
        bool all_bounded = true, crashed = false;
        for (int trial = 0; trial < 256; ++trial) {
            ByteVec b;
            putSync(b);
            // Random header, but keep the version nibble at v2 so the parser
            // does not reject the frame before the walk.
            lcg = lcg * 1664525u + 1013904223u;
            putHeader(b, static_cast<uint8_t>((lcg >> 24) & 0x0F));
            for (int i = 0; i < 200; ++i) {
                lcg = lcg * 1664525u + 1013904223u;
                b.push_back(static_cast<uint8_t>(lcg >> 24));
            }
            sealCrc(b);
            ParsedFrame pf;
            try { FrameParser::parse(b, pf); } catch (...) { crashed = true; }
            if (!packetsWithinPayload(pf, b.size())) all_bounded = false;
        }
        CHECK(!crashed && all_bounded,
              "256 CRC-valid random 200-byte bodies → packets stay inside the "
              "payload region");
    }

    // A frame stamped with a version this build does not decode must be
    // rejected before any v2-offset field is trusted, even with a good CRC.
    {
        ByteVec b;
        putSync(b);
        b.push_back(static_cast<uint8_t>((3 << 4) | 0x02));  // version 3
        b.push_back(0); b.push_back(0); b.push_back(0); b.push_back(1);
        b.push_back(0x00); b.push_back(0xFF);
        for (int i = 0; i < 5; ++i) b.push_back(0);
        for (int i = 0; i < 8; ++i) b.push_back(0x5A);
        sealCrc(b);

        ParsedFrame pf;
        bool ok = FrameParser::parse(b, pf);
        CHECK(!ok && !pf.valid && !pf.version_ok && pf.packets.empty() &&
              pf.version == 3,
              "CRC-valid frame with header version 3 → rejected, no packets");
    }
}

// =========================================================================
// 3. RingBuffer fuzz
// =========================================================================
void test_ringbuffer_fuzz() {
    std::printf("\n=== 3: RingBuffer overflow / empty-read fuzz ===\n");

    // Read from empty → returns 0, writes nothing.
    {
        RingBuffer rb(16);
        float out[8];
        for (auto& v : out) v = -123.f;
        size_t got = rb.read(out, 8);
        CHECK(got == 0, "read from empty RingBuffer returns 0");
    }

    // Write exactly capacity, then one more sample: the extra must not be
    // accepted past capacity (no overflow / UB), and reads return what was
    // written, unchanged.
    {
        const size_t CAP = 16;
        RingBuffer rb(CAP);
        std::vector<float> in(CAP);
        for (size_t i = 0; i < CAP; ++i) in[i] = static_cast<float>(i) + 0.5f;

        size_t w1 = rb.write(in.data(), CAP);
        // Attempt to write one more — capacity is full (SPSC ring typically
        // keeps one slot free, so w1 may be CAP-1; either way the next write of
        // the "one more" sample must not exceed remaining space).
        float extra = 999.f;
        size_t w2 = rb.write(&extra, 1);

        size_t avail = rb.available();
        bool no_overflow = (w1 + w2) <= CAP && avail == (w1 + w2);

        // Drain and verify the data we read matches the first (w1+w2) inputs and
        // is finite (no garbage from an over-write).
        std::vector<float> out(CAP + 4, -1.f);
        size_t got = rb.read(out.data(), out.size());
        bool finite = true;
        for (size_t i = 0; i < got; ++i) if (!std::isfinite(out[i])) finite = false;
        bool drained = (got == avail);

        char label[160];
        std::snprintf(label, sizeof(label),
                      "write CAP then +1: w1=%zu w2=%zu avail=%zu drained=%zu "
                      "no_overflow=%d finite=%d",
                      w1, w2, avail, got, no_overflow ? 1 : 0, finite ? 1 : 0);
        CHECK(no_overflow && finite && drained, label);
    }

    // Hammer write/read interleaved with random counts — must never report
    // more available than capacity nor return NaN.
    {
        const size_t CAP = 64;
        RingBuffer rb(CAP);
        uint32_t lcg = 0x1234567u;
        bool ok = true;
        std::vector<float> scratch(CAP * 2, 0.f);
        for (int iter = 0; iter < 5000; ++iter) {
            lcg = lcg * 1664525u + 1013904223u;
            size_t n = (lcg >> 24) % (CAP + 8);   // can exceed capacity
            for (size_t i = 0; i < n; ++i) scratch[i] = static_cast<float>(iter + i);
            rb.write(scratch.data(), n);
            if (rb.available() > CAP) ok = false;
            lcg = lcg * 1664525u + 1013904223u;
            size_t rd = (lcg >> 24) % (CAP + 8);
            size_t got = rb.read(scratch.data(), rd);
            if (got > rd || got > CAP) ok = false;
            for (size_t i = 0; i < got; ++i) if (!std::isfinite(scratch[i])) ok = false;
        }
        CHECK(ok, "5000 random write/read ops: available<=CAP, no NaN, bounded reads");
    }
}

// =========================================================================
// 4. WAV loader fuzz (cli/wav_io.hpp division guards)
// =========================================================================

/** What the loader did with a hostile WAV. Collapsing "correctly rejected"
 *  and "accepted but produced NaN" into one bool — which is what this
 *  helper used to do — makes the difference between a working guard and a
 *  broken one invisible. */
enum class WavOutcome {
    SetupFailed,        ///< could not even write the scratch file
    Rejected,           ///< readFloat() returned false
    AcceptedClean,      ///< returned true, every sample finite
    AcceptedNonFinite,  ///< returned true with a NaN/inf sample — a defect
};

const char* wavOutcomeName(WavOutcome o) {
    switch (o) {
        case WavOutcome::SetupFailed:       return "setup-failed";
        case WavOutcome::Rejected:          return "rejected";
        case WavOutcome::AcceptedClean:     return "accepted-clean";
        case WavOutcome::AcceptedNonFinite: return "accepted-with-NaN";
    }
    return "?";
}

/** Deletes the scratch WAV however the caller leaves the function. The old
 *  code returned early on the non-finite path and leaked the file. */
struct ScratchFile {
    const char* path;
    explicit ScratchFile(const char* p) : path(p) {}
    ~ScratchFile() { std::remove(path); }
    ScratchFile(const ScratchFile&) = delete;
    ScratchFile& operator=(const ScratchFile&) = delete;
};

// Build an in-memory WAV with caller-chosen fmt fields, write to a temp file,
// and try to read it back. Reports the outcome and, on success, the sample
// count the loader produced.
WavOutcome fuzzWav(uint16_t fmt_code, uint16_t channels, uint32_t sample_rate,
                   uint16_t bits, uint32_t declared_data_len,
                   size_t real_data_bytes, const char* path,
                   size_t* out_samples = nullptr) {
    std::vector<uint8_t> v;
    auto put32 = [&](uint32_t x){ v.push_back(uint8_t(x)); v.push_back(uint8_t(x>>8));
                                  v.push_back(uint8_t(x>>16)); v.push_back(uint8_t(x>>24)); };
    auto put16 = [&](uint16_t x){ v.push_back(uint8_t(x)); v.push_back(uint8_t(x>>8)); };
    v.insert(v.end(), {'R','I','F','F'});
    put32(0);                                  // riff size (ignored by reader)
    v.insert(v.end(), {'W','A','V','E'});
    v.insert(v.end(), {'f','m','t',' '});
    put32(16);                                 // fmt chunk size
    put16(fmt_code);
    put16(channels);
    put32(sample_rate);
    put32(sample_rate * channels * (bits / 8 ? bits / 8 : 1)); // byte rate
    put16(static_cast<uint16_t>(channels * (bits / 8 ? bits / 8 : 1))); // block align
    put16(bits);
    v.insert(v.end(), {'d','a','t','a'});
    put32(declared_data_len);                  // possibly a lie
    for (size_t i = 0; i < real_data_bytes; ++i) v.push_back(static_cast<uint8_t>(i & 0xFF));

    if (out_samples) *out_samples = 0;
    FILE* f = std::fopen(path, "wb");
    if (!f) return WavOutcome::SetupFailed;
    const size_t wrote = std::fwrite(v.data(), 1, v.size(), f);
    const bool closed_ok = (std::fclose(f) == 0);
    ScratchFile guard(path);
    if (wrote != v.size() || !closed_ok) return WavOutcome::SetupFailed;

    std::vector<float> out;
    wav::WavInfo info;
    bool ret = false;
    try { ret = wav::readFloat(path, out, info); } catch (...) { ret = false; }
    if (!ret) return WavOutcome::Rejected;
    if (out_samples) *out_samples = out.size();
    for (float s : out) if (!std::isfinite(s)) return WavOutcome::AcceptedNonFinite;
    return WavOutcome::AcceptedClean;
}

void test_wav_fuzz() {
    std::printf("\n=== 4: WAV loader division-guard fuzz (cli/wav_io.hpp) ===\n");
    // Write the scratch WAV into the OS temp dir, NOT the CWD: under ctest the
    // CWD is the build tree, which here lives on a cloud-synced path where each
    // file create/write/delete can stall for seconds on the sync daemon. Using
    // the system temp dir keeps the file I/O fast and avoids polluting the
    // build directory.
    std::string tmp_path;
    const char* tdir = std::getenv("TEMP");
    if (!tdir) tdir = std::getenv("TMP");
    if (!tdir) tdir = std::getenv("TMPDIR");
    tmp_path = (tdir ? std::string(tdir) : std::string(".")) + "/gw_fuzz_tmp.wav";
    const char* tmp = tmp_path.c_str();

    // Every case below has a deterministic right answer: an outcome AND, when
    // the loader accepts the file, the exact number of samples the real
    // payload can hold (data_len is clamped to the bytes on disk, then
    // divided by bytes-per-sample). Asserting both is what makes this a
    // regression detector — asserting neither, which is what these checks
    // used to do, leaves a clamp regression or a NaN-producing conversion
    // reporting 5/5 PASS.
    struct WavCase {
        const char* tag;
        uint16_t fmt, channels; uint32_t sample_rate; uint16_t bits;
        uint32_t declared; size_t real;
        WavOutcome expect;
        size_t expect_samples;   // only meaningful when accepted
        // Malformed METADATA (not payload) may be refused outright instead;
        // what is never acceptable is a crash, a NaN or a wrong count.
        bool reject_ok;
    };
    const WavCase cases[] = {
        // bits=0 → bytes_per_sample=0 → the guard must reject, not divide.
        { "bits=0 (bytes_per_sample=0) → rejected",
          1, 1, 48000, 0, 64, 64, WavOutcome::Rejected, 0, false },
        // channels=0 → either refused, or num_frames uses max(1, channels)
        // and the buffer is 64 bytes / 2 = 32 finite samples. Never a
        // division by zero.
        { "channels=0 → rejected, or exactly 32 finite samples",
          1, 0, 48000, 16, 64, 64, WavOutcome::AcceptedClean, 32, true },
        // The declared length is a lie: 4 GiB claimed, 8 bytes present. It
        // must clamp to the file, giving 8/2 = 4 samples.
        { "data length=0xFFFFFFFF, 8 real bytes → clamped to 4 samples",
          1, 2, 48000, 16, 0xFFFFFFFFu, 8, WavOutcome::AcceptedClean, 4, false },
        // Same lie on the float32 path: 16 bytes / 4 = 4 samples.
        { "float32 length lie → clamped to 4 finite samples",
          3, 1, 48000, 32, 0xFFFFFF00u, 16, WavOutcome::AcceptedClean, 4, false },
        // 24-bit PCM: 33 bytes present, 3 bytes per sample → 11 samples, and
        // the last one must not read the partial 34th byte.
        { "24-bit PCM, 33 bytes → 11 samples, no partial-sample over-read",
          1, 1, 48000, 24, 0xFFFF0000u, 33, WavOutcome::AcceptedClean, 11, false },
        // A degenerate sample rate is a metadata value, not a decode input:
        // the payload converts to 16 samples, or the file is refused.
        { "sample_rate=0 → rejected, or exactly 16 finite samples",
          1, 1, 0, 16, 32, 32, WavOutcome::AcceptedClean, 16, true },
        // An encoding the loader does not implement must be refused outright
        // rather than silently reinterpreted as one it does.
        { "8-bit PCM (unsupported) → rejected",
          1, 1, 48000, 8, 64, 64, WavOutcome::Rejected, 0, false },
    };

    for (const auto& c : cases) {
        size_t n = 0;
        WavOutcome got = fuzzWav(c.fmt, c.channels, c.sample_rate, c.bits,
                                 c.declared, c.real, tmp, &n);
        bool ok = ((got == c.expect) &&
                   (c.expect != WavOutcome::AcceptedClean || n == c.expect_samples)) ||
                  (c.reject_ok && got == WavOutcome::Rejected);
        char label[224];
        std::snprintf(label, sizeof(label), "%s [got %s, %zu samples]",
                      c.tag, wavOutcomeName(got), n);
        CHECK(ok, label);
    }
}

} // anonymous

// Version-2 files predate the automatic converter filters: they stored the
// old 129-tap default for both directions (which in version 3 FORCES a 129-
// tap filter) and a TX value of 0 that meant "no TX filter" (1 in version 3).
// The loader translates both; a version-3 file is taken as written, and what
// the writer emits (version 4, which keeps version 3's filter fields) must
// read back unchanged.
void test_config_version_migration() {
    std::printf("\n=== Config version 2 -> 3 converter-filter migration ===\n");
    struct Case { const char* tag; const char* json; size_t rx, tx; };
    const Case cases[] = {
        { "v2 129/129 (old defaults) -> auto/auto",
          R"({"version":2,"modem":{"lpf_taps":129,"tx_lpf_taps":129}})", 0, 0 },
        { "v2 65/0 (TX off) -> 65/1",
          R"({"version":2,"modem":{"lpf_taps":65,"tx_lpf_taps":0}})", 65, 1 },
        { "no version key = v2: 129/129 -> auto/auto",
          R"({"modem":{"lpf_taps":129,"tx_lpf_taps":129}})", 0, 0 },
        { "v3 129/129 stays forced",
          R"({"version":3,"modem":{"lpf_taps":129,"tx_lpf_taps":129}})", 129, 129 },
        { "v3 0/1 stays auto/off",
          R"({"version":3,"modem":{"lpf_taps":0,"tx_lpf_taps":1}})", 0, 1 },
    };
    for (const auto& c : cases) {
        AppState st;
        std::vector<std::string> errs;
        const bool ok = deserializeConfig(c.json, st, errs);
        char label[200];
        std::snprintf(label, sizeof(label), "%-42s ok=%d rx=%zu tx=%zu",
                      c.tag, ok ? 1 : 0, st.modem.lpf_taps, st.modem.tx_lpf_taps);
        CHECK(ok && st.modem.lpf_taps == c.rx && st.modem.tx_lpf_taps == c.tx, label);
    }
    {
        AppState a;
        a.modem.lpf_taps    = 129;
        a.modem.tx_lpf_taps = 1;
        const std::string js = serializeConfig(a);
        AppState b;
        std::vector<std::string> errs;
        const bool ok = deserializeConfig(js, b, errs);
        const JsonValue root = JsonReader::parse(js);
        const bool v4 = root.type == JsonValue::Object && root.has("version") &&
                        root.at("version").asInt() == 4;
        CHECK(ok && v4 && b.modem.lpf_taps == 129 && b.modem.tx_lpf_taps == 1,
              "writer emits version 4 and a forced 129 / TX-off reads back unchanged");
    }
}

int main() {
    std::printf("=== Groundwave Malformed-Input Fuzz Suite ===\n");
    test_config_fuzz();
    test_config_version_migration();
    test_frame_parser_fuzz();
    test_ringbuffer_fuzz();
    test_wav_fuzz();
    std::printf("\n=== Result: %d passed, %d failed ===\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
