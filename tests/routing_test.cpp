/**
 * @file routing_test.cpp
 * @brief Routing layer (include/routing.hpp) and the whole-frame ring copies
 *        of the multi-channel device path (include/hw_audio.hpp).
 *
 * No real audio device is opened. The device cases run on miniaudio's null
 * backend (plays to nowhere, captures silence) and only when the build has
 * hardware audio compiled in.
 */
#include "routing.hpp"
#include "hw_audio.hpp"
#include "carrier_link.hpp"
#include "soundcard_modem.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <complex>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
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

bool sameBits(const float* a, const float* b, size_t n) {
    return n == 0 || std::memcmp(a, b, n * sizeof(float)) == 0;
}
float bitsToFloat(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }
uint32_t floatToBits(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }

template <class F>
bool throwsInvalid(F&& f, std::string* what = nullptr) {
    try { f(); } catch (const std::invalid_argument& e) { if (what) *what = e.what(); return true; }
    catch (...) { return false; }
    return false;
}
template <class F>
bool throwsLogic(F&& f) {
    try { f(); } catch (const std::logic_error&) { return true; } catch (...) { return false; }
    return false;
}

CarrierRouting realCarrier(uint16_t tx, uint16_t rx) {
    CarrierRouting c;
    c.tx.kind = RouteKind::Real; c.tx.ch = tx;
    c.rx.kind = RouteKind::Real; c.rx.ch = rx;
    return c;
}
CarrierRouting iqCarrier(uint16_t ti, uint16_t tq, uint16_t ri, uint16_t rq) {
    CarrierRouting c;
    c.tx.kind = RouteKind::IQ; c.tx.ch = ti; c.tx.ch_q = tq;
    c.rx.kind = RouteKind::IQ; c.rx.ch = ri; c.rx.ch_q = rq;
    return c;
}
RoutingConfig baseCfg(uint16_t N, uint16_t M) {
    RoutingConfig c;
    c.device_rate_hz = 48000;
    c.capture_channels = N;
    c.playback_channels = M;
    return c;
}

// ---------------------------------------------------------------------------
// 1. parseRoute / formatRoute
// ---------------------------------------------------------------------------
void test_route_text() {
    std::printf("[route_text]\n");
    const char* good[] = {"real(0)", "real(7)", "real(31)", "iq(0,1)", "iq(31,30)", "iq(10,2)"};
    bool all = true;
    for (const char* g : good) {
        ChannelRoute r; std::string why;
        const bool ok = parseRoute(g, r, why);
        all = all && ok && formatRoute(r) == g && why.empty();
    }
    CHECK(all, "valid forms parse and format back to the same text");
    ChannelRoute r; std::string why;
    parseRoute("iq(3,4)", r, why);
    CHECK(r.kind == RouteKind::IQ && r.ch == 3 && r.ch_q == 4, "iq(3,4) fields");
    parseRoute("real(5)", r, why);
    CHECK(r.kind == RouteKind::Real && r.ch == 5, "real(5) fields");

    const char* bad[] = {"real(32)", "real(-1)", "Real(0)", "REAL(0)", "real(0", "real( 0)",
                         "real(0 )", "iq(0)", "iq(0,1", "iq(0, 1)", "iq( 0,1)", "real()",
                         "", "real(03)", "real(0)x", "iq(1,32)", "iq(,1)", "iq(1,)", "real(+1)",
                         "real(100)", "iq(0,1,2)", " real(0)", "real(0) ", "real0", "iq(a,b)"};
    bool refused = true, sentence = true, untouched = true;
    for (const char* b : bad) {
        ChannelRoute keep; keep.kind = RouteKind::IQ; keep.ch = 9; keep.ch_q = 8;
        ChannelRoute o = keep; std::string w;
        const bool ok = parseRoute(b, o, w);
        refused = refused && !ok;
        const std::string want = std::string("\"") + b + "\" is not a route; write real(<channel>) or "
            "iq(<I channel>,<Q channel>) with 0-based channel numbers.";
        sentence = sentence && w == want;
        untouched = untouched && o.kind == keep.kind && o.ch == keep.ch && o.ch_q == keep.ch_q;
    }
    CHECK(refused, "every invalid form is refused");
    CHECK(sentence, "every refusal carries the exact sentence");
    CHECK(untouched, "a refused parse leaves the output alone");
}

// ---------------------------------------------------------------------------
// 2. validateRouting
// ---------------------------------------------------------------------------
void test_validate() {
    std::printf("[validate]\n");
    auto expect = [](const RoutingConfig& c, const char* want, const char* label) {
        const std::string got = validateRouting(c);
        const bool ok = got == want;
        if (!ok) std::printf("    got:  %s\n    want: %s\n", got.c_str(), want);
        CHECK(ok, label);
    };
    {
        RoutingConfig c = baseCfg(2, 2); c.device_rate_hz = 0;
        expect(c, "The device rate must be above 0 Hz.", "rate 0");
    }
    {
        RoutingConfig c = baseCfg(0, 2);
        expect(c, "The device must have between 1 and 32 capture channels and between 1 and 32 "
                  "playback channels (asked for 0 and 2).", "0 capture channels");
        c = baseCfg(2, 33);
        expect(c, "The device must have between 1 and 32 capture channels and between 1 and 32 "
                  "playback channels (asked for 2 and 33).", "33 playback channels");
    }
    {
        RoutingConfig c = baseCfg(4, 4); c.carriers = {realCarrier(0, 0), realCarrier(4, 0)};
        expect(c, "Carrier 2's transmit route real(4) names channel 4; the device has 4 playback "
                  "channels (0 to 3).", "transmit channel outside");
        c = baseCfg(2, 4); c.carriers = {iqCarrier(0, 1, 0, 2)};
        expect(c, "Carrier 1's receive route iq(0,2) names channel 2; the device has 2 capture "
                  "channels (0 to 1).", "receive I/Q channel outside");
    }
    {
        RoutingConfig c = baseCfg(4, 4); c.carriers = {iqCarrier(1, 1, 0, 1)};
        expect(c, "Carrier 1's transmit route iq(1,1) uses one channel for both I and Q.",
               "I and Q on one channel");
    }
    {
        RoutingConfig c = baseCfg(4, 4);
        CarrierRouting k; k.tx.kind = RouteKind::Real; k.tx.ch = 0;
        k.rx.kind = RouteKind::IQ; k.rx.ch = 0; k.rx.ch_q = 1;
        c.carriers = {k};
        expect(c, "Carrier 1's transmit route is real(0) and its receive route is iq(0,1); both "
                  "must be real or both I/Q.", "kind mismatch");
    }
    {
        RoutingConfig c = baseCfg(4, 4); c.carriers = {iqCarrier(0, 1, 0, 1), realCarrier(1, 3)};
        expect(c, "Playback channel 1 carries an I/Q half of carrier 1 and also carrier 2's real "
                  "route; a channel of an I/Q pair carries nothing else.", "I/Q half and a real route");
        c = baseCfg(4, 4); c.carriers = {iqCarrier(0, 1, 0, 1)};
        PassThroughEntry p; p.capture_ch = 2; p.playback_ch = 0;
        c.pass_through = {p};
        expect(c, "Playback channel 0 carries an I/Q half of carrier 1 and also a pass-through; a "
                  "channel of an I/Q pair carries nothing else.", "I/Q half and a pass-through");
        c = baseCfg(4, 4); c.carriers = {iqCarrier(0, 1, 0, 1), iqCarrier(1, 2, 2, 3)};
        expect(c, "Playback channel 1 carries an I/Q half of carrier 1 and also the other half of "
                  "another pair; a channel of an I/Q pair carries nothing else.",
               "I half of one pair is the Q half of another");
    }
    {
        RoutingConfig c = baseCfg(4, 4); c.carriers = {iqCarrier(0, 1, 0, 1), iqCarrier(0, 2, 2, 3)};
        expect(c, "Carriers 1 and 2 share channel 0 but not the same I/Q pair.", "pairs overlap");
        c = baseCfg(4, 4); c.carriers = {iqCarrier(0, 1, 0, 1), iqCarrier(2, 3, 0, 2)};
        expect(c, "Carriers 1 and 2 share channel 0 but not the same I/Q pair.",
               "receive pairs overlap");
    }
    {
        RoutingConfig c = baseCfg(2, 2);
        PassThroughEntry p; p.capture_ch = 2; p.playback_ch = 0;
        c.pass_through = {p};
        expect(c, "Pass-through 0 names capture channel 2 or playback channel 0, outside the "
                  "device's channels.", "pass-through capture channel outside");
        p.capture_ch = 0; p.playback_ch = 5; c.pass_through = {p};
        expect(c, "Pass-through 0 names capture channel 0 or playback channel 5, outside the "
                  "device's channels.", "pass-through playback channel outside");
        PassThroughEntry a; a.capture_ch = 0; a.playback_ch = 1;
        PassThroughEntry b; b.capture_ch = 1; b.playback_ch = 1;
        c.pass_through = {a, b};
        expect(c, "Playback channel 1 is the target of two pass-through entries; one capture "
                  "channel feeds one playback channel.", "two pass-throughs to one channel");
        a.delay_samples = routing::kMaxPassThroughDelay + 1; c.pass_through = {a};
        expect(c, "Pass-through 0 asks for a delay of 1920001 samples; at most 1920000 are "
                  "allowed.", "delay too long");
        a.delay_samples = routing::kMaxPassThroughDelay; c.pass_through = {a};
        CHECK(validateRouting(c).empty(), "the longest delay is allowed");
    }
    // Allowed combinations.
    {
        RoutingConfig c = baseCfg(3, 3);
        c.carriers = {realCarrier(0, 0), realCarrier(0, 1)};
        CHECK(validateRouting(c).empty(), "two real carriers on one transmit channel (summed), different capture channels");
        PassThroughEntry p; p.capture_ch = 0; p.playback_ch = 0;
        PassThroughEntry q; q.capture_ch = 0; q.playback_ch = 1;
        c.pass_through = {p, q};
        CHECK(validateRouting(c).empty(),
              "a capture channel feeding a carrier and two pass-throughs; pass-through plus carriers on a channel");
        c = baseCfg(4, 4);
        c.carriers = {iqCarrier(0, 1, 0, 1), iqCarrier(0, 1, 0, 1), iqCarrier(2, 3, 2, 3)};
        CHECK(validateRouting(c).empty(), "two I/Q carriers on one pair, a third on a disjoint pair");
        c = baseCfg(2, 2);
        CarrierRouting off = realCarrier(40, 40); off.active = false;
        c.carriers = {off};
        CHECK(validateRouting(c).empty(), "an inactive carrier's routes are not checked");
    }
    {
        RoutingConfig c = baseCfg(1, 1); c.carriers = {iqCarrier(0, 1, 0, 1)};
        std::string what;
        const bool t = throwsInvalid([&] { Router r(c); }, &what);
        CHECK(t && what == validateRouting(c), "the constructor throws invalid_argument with the sentence");
    }
}

// ---------------------------------------------------------------------------
// 3, 4. Deinterleave and gain, FE-04
// ---------------------------------------------------------------------------
std::vector<float> randomInterleaved(std::mt19937& rng, size_t frames, size_t N) {
    std::uniform_real_distribution<float> u(-0.9f, 0.9f);
    std::vector<float> v(frames * N);
    for (float& x : v) x = u(rng);
    return v;
}

void test_deinterleave() {
    std::printf("[deinterleave]\n");
    std::mt19937 rng(1);
    bool exact = true, gain6 = true, nullsOk = true;
    for (uint16_t N = 1; N <= 8; ++N) {
        RoutingConfig c = baseCfg(N, 1);
        c.carriers = {realCarrier(0, 0), realCarrier(0, static_cast<uint16_t>(N - 1))};
        Router r(c);
        const size_t F = 257;
        auto in = randomInterleaved(rng, F, N);
        r.capture(in.data(), F);
        for (size_t car = 0; car < 2; ++car) {
            const size_t ch = car == 0 ? 0 : N - 1;
            std::vector<float> want(F);
            for (size_t k = 0; k < F; ++k) want[k] = in[k * N + ch];
            exact = exact && r.rxReal(car) && sameBits(r.rxReal(car), want.data(), F);
        }
        exact = exact && r.captureFrames() == F;
        nullsOk = nullsOk && r.rxIQ(0) == nullptr;

        RoutingConfig g = c; g.capture_gain_db = 6.f;
        Router rg(g);
        rg.capture(in.data(), F);
        const float gain = static_cast<float>(std::pow(10.0, 6.0 / 20.0));
        for (size_t k = 0; k < F; ++k) {
            const float want = in[k * N + 0] * gain;
            gain6 = gain6 && floatToBits(rg.rxReal(0)[k]) == floatToBits(want);
        }
    }
    CHECK(exact, "N = 1 to 8, 0 dB: rxReal equals its capture channel bit for bit");
    CHECK(gain6, "+6 dB: rxReal equals x * float(10^(6/20)) exactly");
    CHECK(nullsOk, "rxIQ of a real route is null");
    {
        RoutingConfig c = baseCfg(2, 2);
        CarrierRouting off = realCarrier(0, 0); off.active = false;
        c.carriers = {off, iqCarrier(0, 1, 0, 1)};
        Router r(c);
        std::vector<float> in(8, 0.25f);
        r.capture(in.data(), 4);
        CHECK(r.rxReal(0) == nullptr && r.rxIQ(0) == nullptr, "an inactive carrier has neither view");
        CHECK(r.rxReal(1) == nullptr && r.rxIQ(1) != nullptr, "an I/Q carrier has no real view");
        CHECK(r.rxReal(7) == nullptr && r.rxIQ(7) == nullptr, "a carrier index past the end has none");
    }
    // FE-04: independent noise on channel 1 does not reach channel 0's carrier.
    {
        RoutingConfig c = baseCfg(2, 1); c.carriers = {realCarrier(0, 0)};
        Router r(c);
        std::mt19937 g(5);
        std::normal_distribution<float> n(0.f, 0.3f);
        const size_t F = 4800;
        std::vector<float> in(F * 2), sig(F);
        for (size_t k = 0; k < F; ++k) {
            sig[k] = 0.4f * std::sin(0.1f * static_cast<float>(k));
            in[2 * k] = sig[k];
            in[2 * k + 1] = n(g);
        }
        r.capture(in.data(), F);
        CHECK(sameBits(r.rxReal(0), sig.data(), F),
              "FE-04: channel 0's carrier input is channel 0 alone, none of channel 1's noise");
    }
    // Capture statistics.
    {
        RoutingConfig c = baseCfg(2, 1); c.carriers = {realCarrier(0, 0)};
        Router r(c);
        std::vector<float> in = {0.5f, -1.0f, 0.999f, 0.2f, -0.9989f, 0.f, 0.1f, 1.5f};
        r.capture(in.data(), 4);
        const CaptureChannelStats& s0 = r.captureStats(0);
        const CaptureChannelStats& s1 = r.captureStats(1);
        CHECK(s0.peak == 0.999f && s0.clipped_samples == 1 && s0.samples == 4,
              "capture stats channel 0: peak, one sample at the clip level");
        CHECK(s1.peak == 1.5f && s1.clipped_samples == 2 && s1.samples == 4,
              "capture stats channel 1: peak 1.5, two clipped");
        r.resetStats();
        CHECK(r.captureStats(0).samples == 0 && r.captureStats(1).clipped_samples == 0,
              "resetStats clears the capture statistics");
    }
}

// ---------------------------------------------------------------------------
// 5. Pass-through bit exact
// ---------------------------------------------------------------------------
std::vector<float> awkwardSamples(std::mt19937& rng, size_t n) {
    std::vector<float> v(n);
    for (size_t i = 0; i < n; ++i) v[i] = bitsToFloat(static_cast<uint32_t>(rng()));  // every pattern
    // Named values every so often.
    const uint32_t special[] = {0x80000000u, 0x00000000u, 0x00000001u, 0x80000001u, 0x007fffffu,
                                0x3fc00000u /* 1.5 */, 0xbfc00000u, 0x7fc00000u, 0x7fa00001u /* sNaN payload */,
                                0xffc12345u, 0x7f800000u, 0xff800000u, 0x7f7fffffu};
    for (size_t i = 0; i < n; i += 7) v[i] = bitsToFloat(special[(i / 7) % (sizeof(special) / 4)]);
    return v;
}

void test_pass_through_exact() {
    std::printf("[pass_through_exact]\n");
    const uint32_t delays[] = {0, 1, 480, 48000};
    bool allEqual = true, fillOk = true, countsOk = true, zerosOk = true;
    for (uint32_t D : delays) {
        for (int mode = 0; mode < 2; ++mode) {
            RoutingConfig c = baseCfg(2, 2);
            PassThroughEntry p; p.capture_ch = 1; p.playback_ch = 0; p.delay_samples = D;
            c.pass_through = {p};
            Router r(c);
            std::mt19937 rng(100 + D + mode);
            const size_t total = std::max<size_t>(30000, D + 10000);
            // Capture channel 1 carries the awkward data; channel 0 is other data.
            std::vector<float> data = awkwardSamples(rng, total);
            std::vector<float> other = awkwardSamples(rng, total);
            std::vector<float> got(total, 123.f), zerosCh1(total, 123.f);
            size_t pos = 0;
            const size_t irregular[] = {1, 7, 333, 480, 1000, 2, 479, 481, 17};
            size_t ti = 0;
            while (pos < total) {
                size_t F = mode == 0 ? 480 : irregular[ti++ % 9];
                F = std::min(F, total - pos);
                std::vector<float> in(F * 2);
                for (size_t k = 0; k < F; ++k) { in[2 * k] = other[pos + k]; in[2 * k + 1] = data[pos + k]; }
                r.capture(in.data(), F);
                r.beginPlayback(F);
                std::vector<float> out(F * 2);
                r.endPlayback(out.data());
                for (size_t k = 0; k < F; ++k) { got[pos + k] = out[2 * k]; zerosCh1[pos + k] = out[2 * k + 1]; }
                fillOk = fillOk && r.passThroughStats(0).fill == D;
                pos += F;
            }
            std::vector<float> want(total, 0.f);
            for (size_t n = D; n < total; ++n) want[n] = data[n - D];
            allEqual = allEqual && sameBits(got.data(), want.data(), total);
            const std::vector<float> z(total, 0.f);
            zerosOk = zerosOk && sameBits(zerosCh1.data(), z.data(), total);
            const PassThroughStats& st = r.passThroughStats(0);
            countsOk = countsOk && st.underrun_samples == 0 && st.dropped_samples == 0;
        }
    }
    CHECK(allEqual, "D in {0,1,480,48000}, ticks of 480 and irregular: playback = capture delayed by D, memcmp equal (every bit pattern, NaN payloads, -0.0, subnormals, beyond full scale)");
    CHECK(fillOk, "the FIFO fill stays at the delay after every tick");
    CHECK(countsOk, "no underrun and no drop in step");
    CHECK(zerosOk, "the playback channel nothing is routed to is +0.0 bit for bit");
}

void test_pass_through_with_carrier() {
    std::printf("[pass_through_with_carrier]\n");
    RoutingConfig c = baseCfg(2, 2);
    PassThroughEntry p; p.capture_ch = 0; p.playback_ch = 0; p.delay_samples = 480;
    c.pass_through = {p};
    c.carriers = {realCarrier(0, 1)};
    Router r(c);
    std::mt19937 rng(9);
    std::uniform_real_distribution<float> u(-0.5f, 0.5f);
    const size_t total = 9600, F = 480;
    std::vector<float> x(total), a(total), out0(total);
    for (size_t i = 0; i < total; ++i) { x[i] = u(rng); a[i] = u(rng); }
    for (size_t pos = 0; pos < total; pos += F) {
        std::vector<float> in(F * 2, 0.f);
        for (size_t k = 0; k < F; ++k) in[2 * k] = x[pos + k];
        r.capture(in.data(), F);
        r.beginPlayback(F);
        r.addReal(0, &a[pos], F);
        std::vector<float> out(F * 2);
        r.endPlayback(out.data());
        for (size_t k = 0; k < F; ++k) out0[pos + k] = out[2 * k];
    }
    bool bitSum = true, rounding = true;
    for (size_t n = 0; n < total; ++n) {
        const float pass = n >= 480 ? x[n - 480] : 0.f;
        bitSum = bitSum && floatToBits(out0[n]) == floatToBits(pass + a[n]);
        const double err = std::fabs(static_cast<double>(out0[n] - a[n]) - pass);
        rounding = rounding && err <= std::ldexp(1.0, -23) * (std::fabs(pass) + std::fabs(a[n])) + std::ldexp(1.0, -149);
    }
    CHECK(bitSum, "pass-through plus a carrier equals the float sum pass + carrier, bit for bit");
    CHECK(rounding, "output minus carrier equals the delayed input within 2^-23 (|pass| + |carrier|)");
}

// ---------------------------------------------------------------------------
// 6b. Pass-through skip and insert: the margin's correction shifts the
// pass-through and leaves the carrier's samples where they are
// ---------------------------------------------------------------------------
void test_pass_shift() {
    std::printf("[pass_shift]\n");
    const size_t F = 480, delay = 480, blocks = 20;
    // Per block: frames to skip from the head of the pass-through, frames of
    // zeros to put ahead of it.
    struct Corr { size_t skip, insert; };
    const Corr corr[blocks] = {
        {0, 0}, {0, 0}, {7, 0}, {0, 0}, {0, 5}, {0, 0}, {0, 0}, {480, 0}, {0, 0}, {0, 0},
        {3, 0}, {0, 480}, {0, 0}, {900, 0}, {0, 0}, {11, 0}, {0, 0}, {0, 0}, {0, 0}, {0, 0}};
    std::mt19937 rng(31);
    std::uniform_real_distribution<float> u(-0.5f, 0.5f);
    const size_t total = F * blocks;
    std::vector<float> x(total), a(total * 2);
    for (float& v : x) v = u(rng);
    for (float& v : a) v = u(rng);
    // A quiet capture (all +0.0) gives the carrier's own samples alone.
    for (int silent = 0; silent < 2; ++silent) {
        RoutingConfig c = baseCfg(2, 2);
        PassThroughEntry p; p.capture_ch = 0; p.playback_ch = 0; p.delay_samples = delay;
        c.pass_through = {p};
        c.carriers = {realCarrier(0, 1)};
        Router r(c);
        std::vector<float> out0, expect;
        size_t apos = 0;        // carrier samples consumed so far
        size_t popped = 0;      // pass-through frames popped so far
        bool lenOk = true;
        for (size_t blk = 0; blk < blocks; ++blk) {
            std::vector<float> in(F * 2, 0.f);
            if (!silent) for (size_t k = 0; k < F; ++k) in[2 * k] = x[blk * F + k];
            r.capture(in.data(), F);
            const size_t skip = std::min(corr[blk].skip, F), ins = corr[blk].insert;
            const size_t L = r.beginPlayback(F, corr[blk].skip, ins);
            lenOk = lenOk && L == F - skip + ins;
            r.addReal(0, &a[apos], L);
            std::vector<float> out(L * 2);
            const size_t got = r.endPlayback(out.data());
            lenOk = lenOk && got == L;
            for (size_t k = 0; k < L; ++k) out0.push_back(out[2 * k]);
            // Expected pass-through of this block: ins zeros, then the popped
            // frames skip..F-1 (the popped stream is the input delayed).
            for (size_t k = 0; k < L; ++k) {
                float pass = 0.f;
                if (k >= ins) {
                    const size_t n = popped + skip + (k - ins);
                    pass = (!silent && n >= delay) ? x[n - delay] : 0.f;
                }
                expect.push_back(pass + a[apos + k]);
            }
            apos += L;
            popped += F;
        }
        CHECK(lenOk, silent ? "silent capture: every block is frames - skip + insert long"
                            : "every block is frames - skip + insert long, endPlayback returns it");
        bool exact = out0.size() == expect.size();
        for (size_t n = 0; exact && n < out0.size(); ++n)
            exact = floatToBits(out0[n]) == floatToBits(expect[n]);
        CHECK(exact, silent ? "the carrier's samples come out in order, unchanged by any skip or insert"
                            : "pass-through is the input shifted by exactly skip and insert, carrier samples unchanged (bit for bit sum)");
        CHECK(r.passThroughStats(0).underrun_samples == 0,
              "a skip or insert is not an underrun; the FIFO gave frames every block");
    }
    // Insert and skip of 0 leave the exact path alone: the bit-exact copy of
    // the pass-through with an explicit (0, 0).
    {
        RoutingConfig c = baseCfg(1, 1);
        PassThroughEntry p; p.capture_ch = 0; p.playback_ch = 0; p.delay_samples = 5;
        c.pass_through = {p};
        Router r(c);
        std::vector<float> in(100);
        for (size_t i = 0; i < in.size(); ++i) in[i] = bitsToFloat(0x7fc00001u + static_cast<uint32_t>(i));
        in[3] = -0.f; in[4] = bitsToFloat(1u);
        r.capture(in.data(), 100);
        const size_t L = r.beginPlayback(100, 0, 0);
        std::vector<float> out(L);
        r.endPlayback(out.data());
        bool ok = L == 100;
        for (size_t i = 5; i < 100; ++i) ok = ok && floatToBits(out[i]) == floatToBits(in[i - 5]);
        CHECK(ok, "skip 0, insert 0: bit-exact delayed copy including NaN payloads, -0.0 and subnormals");
    }
}

// ---------------------------------------------------------------------------
// 7, 8, 10. Summing, I/Q transmit, full scale
// ---------------------------------------------------------------------------
void test_summing() {
    std::printf("[summing]\n");
    {
        RoutingConfig c = baseCfg(1, 3);
        PassThroughEntry p; p.capture_ch = 0; p.playback_ch = 1; p.delay_samples = 0;
        c.pass_through = {p};
        c.carriers = {realCarrier(1, 0), realCarrier(1, 0)};
        Router r(c);
        const size_t F = 4;
        // Pass 1e8, a = 1, b = -1e8: ((1e8 + 1) + -1e8) is 0 in float; any other order is 1.
        const float cap[F] = {1e8f, 3.f, -0.f, 0.1f};
        const float a[F] = {1.f, 0.2f, 0.f, 0.3f};
        const float b[F] = {-1e8f, 0.5f, 0.f, 0.7f};
        r.capture(cap, F);
        r.beginPlayback(F);
        r.addReal(0, a, F);
        r.addReal(1, b, F);
        std::vector<float> out(F * 3);
        r.endPlayback(out.data());
        bool order = true, zeros = true;
        for (size_t k = 0; k < F; ++k) {
            const float want = (cap[k] + a[k]) + b[k];
            order = order && floatToBits(out[3 * k + 1]) == floatToBits(want);
            zeros = zeros && floatToBits(out[3 * k]) == 0u && floatToBits(out[3 * k + 2]) == 0u;
        }
        CHECK(order && out[1] == 0.f, "pass-through plus two carriers on one channel is ((pass + a) + b), in call order");
        CHECK(zeros, "channels nobody routes to are +0.0 bit for bit");
    }
    {
        RoutingConfig c = baseCfg(1, 2);
        c.carriers = {realCarrier(0, 0), realCarrier(0, 0)};
        Router r(c);
        const float a[3] = {0.1f, -0.2f, 0.3f}, b[3] = {0.4f, 0.25f, -0.3f}, t[2] = {0.01f, 0.02f};
        float cap = 0.f;
        r.capture(&cap, 1);
        r.beginPlayback(3);
        r.addReal(0, a, 3);
        r.addReal(1, b, 3);
        r.addToChannel(1, t, 2);
        std::vector<float> out(6);
        r.endPlayback(out.data());
        bool ok = true;
        for (size_t k = 0; k < 3; ++k) {
            ok = ok && floatToBits(out[2 * k]) == floatToBits(a[k] + b[k]);
            const float tone = k < 2 ? t[k] : 0.f;
            ok = ok && floatToBits(out[2 * k + 1]) == floatToBits(0.f + tone);
        }
        CHECK(ok, "two carriers on one channel are the sample sum; addToChannel adds from frame 0");
    }
    {
        RoutingConfig c = baseCfg(2, 4);
        c.carriers = {iqCarrier(2, 3, 0, 1)};
        Router r(c);
        std::vector<ComplexSample> z = {{0.1f, -0.2f}, {-0.f, 0.5f}, {1.25f, -1.25f}};
        std::vector<float> cap(6, 0.f);
        r.capture(cap.data(), 3);
        r.beginPlayback(3);
        r.addIQ(0, z.data(), 3);
        std::vector<float> out(12);
        r.endPlayback(out.data());
        bool ok = true;
        for (size_t k = 0; k < 3; ++k) {
            ok = ok && floatToBits(out[4 * k + 2]) == floatToBits(0.f + z[k].real());
            ok = ok && floatToBits(out[4 * k + 3]) == floatToBits(0.f + z[k].imag());
            ok = ok && out[4 * k] == 0.f && out[4 * k + 1] == 0.f;
        }
        CHECK(ok, "addIQ: real parts on I, imaginary parts on Q, nothing on the other channels");
    }
    {
        RoutingConfig c = baseCfg(1, 2);
        c.carriers = {realCarrier(0, 0)};
        Router r(c);
        float cap = 0.f; r.capture(&cap, 1);
        r.beginPlayback(4);
        const float x[5] = {1, 2, 3, 4, 5};
        std::vector<ComplexSample> z(2);
        CHECK(throwsLogic([&] { r.addReal(0, x, 5); }), "addReal with n > frames throws");
        CHECK(throwsLogic([&] { r.addIQ(0, z.data(), 2); }), "addIQ on a real route throws");
        CHECK(throwsLogic([&] { r.addReal(3, x, 1); }), "addReal on a carrier that does not exist throws");
        bool oor = false;
        try { r.addToChannel(2, x, 1); } catch (const std::out_of_range&) { oor = true; }
        CHECK(oor, "addToChannel on a channel the device does not have throws out_of_range");
        std::vector<float> out(8);
        r.endPlayback(out.data());
        CHECK(throwsLogic([&] { r.endPlayback(out.data()); }), "endPlayback without beginPlayback throws");
        RoutingConfig q = baseCfg(2, 2);
        q.carriers = {iqCarrier(0, 1, 0, 1)};
        Router rq(q);
        float cap2[2] = {0, 0}; rq.capture(cap2, 1);
        rq.beginPlayback(2);
        CHECK(throwsLogic([&] { rq.addReal(0, x, 1); }), "addReal on an I/Q route throws");
    }
}

void test_full_scale() {
    std::printf("[full_scale]\n");
    RoutingConfig c = baseCfg(1, 2);
    c.carriers = {realCarrier(0, 0), realCarrier(0, 0)};
    Router r(c);
    float cap = 0.f; r.capture(&cap, 1);
    const float a[4] = {0.9f, 0.5f, 1.0f, -0.8f}, b[4] = {0.6f, 0.1f, 0.f, -0.7f};
    const float other[4] = {0.9f, 0.9f, 0.9f, 0.9f};
    r.beginPlayback(4);
    r.addReal(0, a, 4);
    r.addReal(1, b, 4);
    r.addToChannel(1, other, 4);
    std::vector<float> out(8);
    r.endPlayback(out.data());
    const PlaybackChannelStats& s0 = r.playbackStats(0);
    const PlaybackChannelStats& s1 = r.playbackStats(1);
    CHECK(out[0] == 0.9f + 0.6f && floatToBits(out[0]) == floatToBits(0.9f + 0.6f),
          "a sum beyond full scale is written as it is, unlimited");
    CHECK(floatToBits(out[6]) == floatToBits(-0.8f + -0.7f) && out[4] == 1.0f,
          "negative overshoot and exactly 1.0 are written unchanged");
    CHECK(s0.over_full_scale == 2 && s0.over_now && r.overFullScale(),
          "over_full_scale counts |x| > 1.0 (1.5 and -1.5; exactly 1.0 is full scale, not over), over_now, overFullScale");
    CHECK(std::fabs(s0.peak - 1.5f) < 1e-6f && std::fabs(s0.peak_dbfs - 3.5218f) < 1e-3f,
          "peak 1.5 reads 3.52 dBFS");
    CHECK(s1.over_full_scale == 0 && !s1.over_now && s1.peak == 0.9f, "the other channel is not over");
    r.beginPlayback(2);
    r.addToChannel(0, other, 2);
    r.endPlayback(out.data());
    CHECK(!r.playbackStats(0).over_now && r.playbackStats(0).over_full_scale == 2 && !r.overFullScale(),
          "the next block under full scale clears over_now and keeps the count");
    r.beginPlayback(2);
    r.endPlayback(out.data());
    CHECK(r.playbackStats(1).peak_dbfs == -200.f && r.playbackStats(1).samples == 8, "silence reads -200 dBFS");
    r.resetStats();
    CHECK(r.playbackStats(0).over_full_scale == 0 && r.playbackStats(0).samples == 0, "resetStats clears playback statistics");
    // One sample just above 1.0.
    r.beginPlayback(1);
    const float just = bitsToFloat(0x3f800001u);
    r.addToChannel(1, &just, 1);
    r.endPlayback(out.data());
    CHECK(r.playbackStats(1).over_full_scale == 1, "1.0000001 counts as over");
}

// ---------------------------------------------------------------------------
// 9. I/Q receive
// ---------------------------------------------------------------------------
struct IqRun {
    Router r;
    size_t n = 0;
    explicit IqRun(const RoutingConfig& c) : r(c) {}
    // Feed `count` samples from gen(n) -> (I, Q) in ticks of 480; return outputs.
    template <class G>
    std::vector<ComplexSample> feed(size_t count, G gen) {
        std::vector<ComplexSample> out;
        out.reserve(count);
        const size_t T = 480;
        std::vector<float> in(2 * T);
        for (size_t done = 0; done < count; done += T) {
            const size_t F = std::min(T, count - done);
            for (size_t k = 0; k < F; ++k) {
                const std::pair<float, float> s = gen(n + done + k);
                in[2 * k] = s.first; in[2 * k + 1] = s.second;
            }
            r.capture(in.data(), F);
            const ComplexSample* z = r.rxIQ(0);
            for (size_t k = 0; k < F; ++k) out.push_back(z[k]);
        }
        n += count;
        return out;
    }
};

RoutingConfig iqCfg(bool balance, double cutoff) {
    RoutingConfig c = baseCfg(2, 2);
    c.carriers = {iqCarrier(0, 1, 0, 1)};
    c.iq_balance = balance;
    c.iq_dc_cutoff_hz = cutoff;
    return c;
}

// Amplitudes of the +f and -f components of z over n samples starting at index n0.
void toneParts(const ComplexSample* z, size_t n, size_t n0, double f, double fs, double& pos, double& neg) {
    std::complex<double> a(0, 0), b(0, 0);
    for (size_t k = 0; k < n; ++k) {
        const double ph = 2.0 * M_PI * f * static_cast<double>(n0 + k) / fs;
        const std::complex<double> e(std::cos(ph), std::sin(ph));
        const std::complex<double> v(z[k].real(), z[k].imag());
        a += v * std::conj(e);
        b += v * e;
    }
    pos = std::abs(a) / static_cast<double>(n);
    neg = std::abs(b) / static_cast<double>(n);
}

void test_iq_receive() {
    std::printf("[iq_receive]\n");
    const double fs = 48000.0;
    // DC removal and passband, balance off.
    {
        IqRun run(iqCfg(false, 5.0));
        const size_t n = 48000 + 4800;
        auto out = run.feed(n, [&](size_t k) {
            const double ph = 2.0 * M_PI * 1000.0 * static_cast<double>(k) / fs;
            return std::make_pair(static_cast<float>(0.1 + 0.3 * std::cos(ph)),
                                  static_cast<float>(-0.05 + 0.3 * std::sin(ph)));
        });
        std::complex<double> mean(0, 0);
        const size_t m = 4800;
        for (size_t k = n - m; k < n; ++k) mean += std::complex<double>(out[k].real(), out[k].imag());
        mean /= static_cast<double>(m);
        std::printf("    DC residual after 1.1 s: %.3e\n", std::abs(mean));
        CHECK(std::abs(mean) < 1e-4, "DC offset (0.1, -0.05) removed to below 1e-4 after 1 s at 5 Hz cutoff");
        double pos, neg;
        toneParts(&out[n - m], m, n - m, 1000.0, fs, pos, neg);
        const double db = 20.0 * std::log10(pos / 0.3);
        std::printf("    1 kHz tone gain: %.5f dB, image %.1f dB\n", db, 20.0 * std::log10(std::max(neg, 1e-12) / pos));
        CHECK(std::fabs(db) < 0.01, "a 1 kHz tone passes within 0.01 dB");
    }
    // A negative-frequency tone keeps its sign through the route.
    {
        IqRun run(iqCfg(true, 5.0));
        auto out = run.feed(48000, [&](size_t k) {
            const double ph = -2.0 * M_PI * 3000.0 * static_cast<double>(k) / fs;
            return std::make_pair(static_cast<float>(0.4 * std::cos(ph)), static_cast<float>(0.4 * std::sin(ph)));
        });
        double pos, neg;
        toneParts(&out[24000], 9600, 24000, -3000.0, fs, pos, neg);
        CHECK(pos > 0.39 && neg < 0.01, "a complex tone at -3 kHz comes out at -3 kHz");
    }
    // Imbalance corrected by adaptation.
    const double f = 1000.0;
    const double eps = 0.05, phi = 3.0 * M_PI / 180.0;
    auto imbalanced = [&](double amp, double fq, double e, double ph) {
        return [=](size_t k) {
            const double w = 2.0 * M_PI * fq * static_cast<double>(k) / fs;
            return std::make_pair(static_cast<float>(amp * std::cos(w)),
                                  static_cast<float>(amp * (1.0 + e) * std::sin(w + ph)));
        };
    };
    {
        IqRun off(iqCfg(false, 5.0));
        auto o = off.feed(48000, imbalanced(0.3, f, eps, phi));
        double pos, neg;
        toneParts(&o[24000], 24000, 24000, f, fs, pos, neg);
        std::printf("    image rejection with balance off: %.1f dB\n", 20.0 * std::log10(pos / neg));
        CHECK(20.0 * std::log10(pos / neg) < 35.0, "the imbalance of 5 % and 3 degrees is there to be corrected (balance off: image above -35 dB)");

        IqRun on(iqCfg(true, 5.0));
        const size_t secs = 30;
        auto a = on.feed(secs * 48000, imbalanced(0.3, f, eps, phi));
        toneParts(&a[a.size() - 48000], 48000, a.size() - 48000, f, fs, pos, neg);
        const double irr = 20.0 * std::log10(pos / neg);
        std::printf("    image rejection after %zu s adaptation: %.1f dB\n", secs, irr);
        CHECK(irr >= 40.0, "image rejection >= 40 dB after adaptation (5 % and 3 degrees)");
    }
    // Frozen balance: constant bit for bit, adaptation resumes on release.
    {
        IqRun run(iqCfg(true, 0.0));   // DC blocker off, so the correction is the whole transform
        run.feed(20 * 48000, imbalanced(0.3, f, eps, phi));
        auto probe = [&](float& al, float& be, float& ga) {
            auto o1 = run.feed(1, [](size_t) { return std::make_pair(1.f, 0.f); });
            auto o2 = run.feed(1, [](size_t) { return std::make_pair(0.f, 1.f); });
            al = o1[0].real(); be = o1[0].imag(); ga = o2[0].imag();
        };
        run.r.freezeIqBalance(0, true);
        float a1, b1, g1;
        probe(a1, b1, g1);
        CHECK(b1 != 0.f && (a1 != 1.f || g1 != 1.f), "adaptation moved the correction away from identity");
        // 10 s of changing input: another imbalance, another amplitude, another frequency.
        const size_t n = 10 * 48000;
        std::vector<float> ins;   // reconstruct the generator to compare against the frozen matrix
        auto gen = [&](size_t k) {
            const double w = 2.0 * M_PI * (2000.0 + 500.0 * std::sin(1e-4 * static_cast<double>(k))) * static_cast<double>(k) / fs;
            const double amp = 0.1 + 0.4 * std::fabs(std::sin(2e-5 * static_cast<double>(k)));
            return std::make_pair(static_cast<float>(amp * std::cos(w)),
                                  static_cast<float>(amp * 1.2 * std::sin(w + 0.3)));
        };
        const size_t start = run.n;
        auto o = run.feed(n, gen);
        bool matrix = true;
        for (size_t k = 0; k < n; ++k) {
            const std::pair<float, float> in = gen(start + k);
            const float ei = a1 * in.first;
            const float eq = b1 * in.first + g1 * in.second;
            matrix = matrix && floatToBits(o[k].real()) == floatToBits(ei) && floatToBits(o[k].imag()) == floatToBits(eq);
        }
        float a2, b2, g2;
        probe(a2, b2, g2);
        CHECK(floatToBits(a1) == floatToBits(a2) && floatToBits(b1) == floatToBits(b2) && floatToBits(g1) == floatToBits(g2),
              "frozen: the correction is bitwise constant over 10 s of changing input");
        CHECK(matrix, "frozen: every output sample equals the frozen correction applied to its input, bit for bit");
        run.r.freezeIqBalance(0, false);
        run.feed(10 * 48000, gen);
        run.r.freezeIqBalance(0, true);
        float a3, b3, g3;
        probe(a3, b3, g3);
        CHECK(floatToBits(a3) != floatToBits(a1) || floatToBits(b3) != floatToBits(b1) || floatToBits(g3) != floatToBits(g1),
              "released: the balance adapts again");
    }
    // Two carriers on one pair: the pair stays frozen while either holds a freeze.
    {
        RoutingConfig c = baseCfg(2, 2);
        c.carriers = {iqCarrier(0, 1, 0, 1), iqCarrier(0, 1, 0, 1)};
        c.iq_dc_cutoff_hz = 0.0;
        IqRun run(c);
        run.feed(20 * 48000, imbalanced(0.3, f, eps, phi));
        run.r.freezeIqBalance(0, true);
        run.r.freezeIqBalance(1, true);
        auto probe = [&](float& be) {
            auto o1 = run.feed(1, [](size_t) { return std::make_pair(1.f, 0.f); });
            be = o1[0].imag();
        };
        float b1; probe(b1);
        run.r.freezeIqBalance(0, false);          // carrier 1 still holds it
        run.feed(5 * 48000, imbalanced(0.2, 3000.0, 0.2, 0.3));
        float b2; probe(b2);
        CHECK(floatToBits(b1) == floatToBits(b2), "the pair stays frozen while one of its carriers holds a freeze");
        CHECK(run.r.rxIQ(1) == run.r.rxIQ(0), "carriers on one pair share the processed samples");
        run.r.freezeIqBalance(1, false);
        run.r.freezeIqBalance(0, true);
        run.r.freezeIqBalance(0, false);
        run.feed(5 * 48000, imbalanced(0.2, 3000.0, 0.2, 0.3));
        run.r.freezeIqBalance(0, true);
        float b3; probe(b3);
        CHECK(floatToBits(b3) != floatToBits(b1), "released by both: adaptation runs");
    }
}

// ---------------------------------------------------------------------------
// 10. An I/Q OFDM carrier through the router with the DC blocker on
// ---------------------------------------------------------------------------

// The band of an I/Q carrier that straddles 0 Hz (the SSB plan at complex baseband:
// FFT 256 at 8 kHz, spacing 31.25 Hz, cyclic prefix 1/8 = 4 ms, subcarriers -38..-1
// and 1..38, the DC bin unused as derivePlan leaves it) is sent through
// CarrierTx, noise, the router's I/Q receive path (balance off, so the blocker is
// the only change), and CarrierRx.
int linkMode(Modulation m, FECRate r) {
    for (unsigned i = 0; i < kLinkModeCapacity; ++i) {
        const LinkMode* lm = gw::linkMode(static_cast<uint8_t>(i));
        if (lm && lm->mod == m && lm->rate == r && lm->repeat == 1 && i < kLinkModeLowRateFrom)
            return static_cast<int>(i);
    }
    return -1;
}

struct DcLink {
    size_t cw = 0, ok = 0;
};

// `first` and `count` give one run [first, first + count) of subcarriers, or two when
// `first2` is nonzero. `cp` is the cyclic prefix in samples.
DcLink dcLink(double cutoff_hz, Modulation m, FECRate r, double esn0_db, size_t nframes,
              uint32_t seeds, int first, size_t count, int first2, size_t count2,
              uint32_t fft = 256, uint32_t rate = 8000, uint32_t cp = 32) {
    DcLink res;
    for (uint32_t sd = 1; sd <= seeds; ++sd) {
        OFDMParams o;
        o.fft_size = static_cast<uint16_t>(fft); o.sample_rate = rate; o.cp_samples = cp;
        CarrierRun a; a.first_freq = first; a.count = count;
        o.explicit_runs = {a};
        if (count2) { CarrierRun b; b.first_freq = first2; b.count = count2; o.explicit_runs.push_back(b); }
        const int q = linkMode(Modulation::QPSK, FECRate::Rate_1_2);
        const int mi = linkMode(m, r);
        CarrierLinkConfig cfg = makeCarrierLinkConfig(o, static_cast<uint8_t>(q), 0.100, 1.0);
        cfg.tx_mode = static_cast<uint8_t>(mi);
        const std::string why = validateCarrierLinkConfig(cfg);
        if (!why.empty()) { std::printf("    config refused: %s\n", why.c_str()); return res; }
        CarrierTx tx(cfg);
        std::mt19937 rng(0x7EC10000u + sd);
        ComplexBuf x;
        for (size_t f = 0; f < nframes; ++f) {
            while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 64) {
                std::vector<uint8_t> d(120);
                for (auto& b : d) b = static_cast<uint8_t>(rng());
                tx.push(0, d.data(), d.size());
            }
            tx.emitFrame(x);
        }
        // Noise for a data-cell Es/N0, the convention of carrier_link_test.
        const SubcarrierAllocation al = computeAllocation(cfg.ofdm);
        const double g = std::pow(10.0, cfg.ofdm.pilot_boost_db / 10.0);
        const double carriers = static_cast<double>(al.dataCount()) + g * static_cast<double>(al.pilotCount());
        const double ds = static_cast<double>(levelScales(cfg.ofdm, al).data);
        const double n = static_cast<double>(cfg.ofdm.fft_size);
        const double sigma2 = ds * ds * carriers / (n * n) * n / (carriers * std::pow(10.0, esn0_db / 10.0));
        std::mt19937 nr(0x5EED8000u + sd);
        std::normal_distribution<double> nd(0.0, std::sqrt(sigma2 / 2.0));
        float peak = 0.f;
        for (auto& v : x) {
            v += ComplexSample(static_cast<float>(nd(nr)), static_cast<float>(nd(nr)));
            peak = std::max(peak, std::max(std::fabs(v.real()), std::fabs(v.imag())));
        }
        const float sc = 0.5f / peak;
        RoutingConfig rc = baseCfg(2, 2);
        rc.device_rate_hz = rate;
        rc.carriers = {iqCarrier(0, 1, 0, 1)};
        rc.iq_balance = false;
        rc.iq_dc_cutoff_hz = cutoff_hz;
        Router router(rc);
        CarrierRx rx(cfg);
        const size_t T = 400;
        std::vector<float> in(2 * T);
        ComplexBuf out(T);
        for (size_t i = 0; i < x.size(); i += T) {
            const size_t F = std::min(T, x.size() - i);
            for (size_t k = 0; k < F; ++k) { in[2 * k] = x[i + k].real() * sc; in[2 * k + 1] = x[i + k].imag() * sc; }
            router.capture(in.data(), F);
            const ComplexSample* z = router.rxIQ(0);
            for (size_t k = 0; k < F; ++k) out[k] = ComplexSample(z[k].real() / sc, z[k].imag() / sc);
            rx.process(out.data(), F);
        }
        res.cw += rx.stats().codewords;
        res.ok += rx.stats().codewords_ok;
    }
    return res;
}

void test_iq_dc_carrier() {
    std::printf("[iq_dc_carrier]\n");
    // The rule: cutoff at most a tenth of the nearest used subcarrier's distance from 0 Hz.
    CHECK(std::fabs(iqDcBlockerMaxCutoffHz(31.25) - 3.125) < 1e-9, "limit for a nearest subcarrier at 31.25 Hz is 3.125 Hz");
    CHECK(iqDcBlockerMaxCutoffHz(0.0) == 0.0, "a used subcarrier at 0 Hz leaves no safe cutoff");
    CHECK(iqDcBlockerProblem(0.0, 31.25).empty(), "blocker off: no problem");
    CHECK(iqDcBlockerProblem(3.0, 31.25).empty(), "3 Hz against 31.25 Hz: no problem");
    {
        const std::string why = iqDcBlockerProblem(5.0, 31.25);
        std::printf("    sentence at 5 Hz: %s\n", why.c_str());
        CHECK(why.find("cutoff of 5 Hz") != std::string::npos && why.find("Lower the cutoff to 3.12") != std::string::npos &&
              why.find("1024-QAM 8/9") != std::string::npos, "5 Hz against 31.25 Hz: sentence names the cutoff and the cutoff to use");
        const std::string dc = iqDcBlockerProblem(1.0, 0.0);
        CHECK(dc.find("subcarrier at 0 Hz") != std::string::npos, "a used subcarrier at 0 Hz: sentence says the blocker removes it");
    }
    // Measured: 1024-QAM 8/9 at 45 dB Es/N0, three seeds of 20 frames, through CarrierTx, noise,
    // the router's I/Q receive path (balance off), and CarrierRx. The SSB plan (FFT 256 at 8 kHz,
    // spacing 31.25 Hz, 4 ms prefix, subcarriers -38..-1 and 1..38) and a coarser one
    // (FFT 128, spacing 62.5 Hz, subcarriers -19..-1 and 1..19).
    struct V { const char* name; uint32_t fft, cp; int last; double nearest; };
    const V vs[] = {{"SSB plan, FFT 256 at 8 kHz, 4 ms prefix", 256, 32, 38, 31.25},
                    {"FFT 128 at 8 kHz, 2 ms prefix", 128, 16, 19, 62.5}};
    for (const V& v : vs) {
        std::printf("    %s, 1024-QAM 8/9 at 45 dB:\n", v.name);
        for (double fc : {0.0, 1.0, 3.0, 5.0, 7.0, 10.0, 20.0}) {
            const DcLink l = dcLink(fc, Modulation::QAM1024, FECRate::Rate_8_9, 45.0, 20, 3, -v.last, static_cast<size_t>(v.last), 1,
                                    static_cast<size_t>(v.last), v.fft, 8000, v.cp);
            const bool safe = iqDcBlockerProblem(fc, v.nearest).empty();
            std::printf("      cutoff %4.0f Hz: %3zu of %zu codewords; rule says %s\n", fc, l.ok, l.cw, safe ? "safe" : "unsafe");
            char msg[200];
            if (safe) {
                std::snprintf(msg, sizeof msg, "%s, cutoff %.0f Hz is within the rule: no codeword lost (%zu of %zu)", v.name, fc, l.ok, l.cw);
                CHECK(l.cw >= 200 && l.ok == l.cw, msg);
            } else if (fc >= 10.0) {
                std::snprintf(msg, sizeof msg, "%s, cutoff %.0f Hz is outside the rule: under a quarter of the codewords survive (%zu of %zu)", v.name, fc, l.ok, l.cw);
                CHECK(l.cw >= 200 && l.ok * 4 < l.cw, msg);
            } else {
                std::snprintf(msg, sizeof msg, "%s, cutoff %.0f Hz is outside the rule: codewords are lost (%zu of %zu)", v.name, fc, l.ok, l.cw);
                CHECK(l.cw >= 200 && l.ok < l.cw, msg);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 11. softwareLoopback
// ---------------------------------------------------------------------------
void test_loopback() {
    std::printf("[loopback]\n");
    std::mt19937 rng(3);
    const size_t F = 50;
    const uint16_t M = 3;
    std::vector<float> pb = awkwardSamples(rng, F * M);
    {
        std::vector<float> cap(F * 2, 9.f);
        softwareLoopback(pb.data(), M, cap.data(), 2, F, {});
        bool ok = true;
        for (size_t k = 0; k < F; ++k)
            for (size_t c = 0; c < 2; ++c) ok = ok && floatToBits(cap[k * 2 + c]) == floatToBits(pb[k * M + c]);
        CHECK(ok, "identity map, bit exact");
        std::vector<float> cap5(F * 5, 9.f);
        softwareLoopback(pb.data(), M, cap5.data(), 5, F, {});
        bool z = true;
        for (size_t k = 0; k < F; ++k) {
            for (size_t c = 0; c < 3; ++c) z = z && floatToBits(cap5[k * 5 + c]) == floatToBits(pb[k * M + c]);
            for (size_t c = 3; c < 5; ++c) z = z && floatToBits(cap5[k * 5 + c]) == 0u;
        }
        CHECK(z, "identity map with more capture channels than playback: zeros beyond");
    }
    {
        std::vector<float> cap(F * 4, 9.f);
        softwareLoopback(pb.data(), M, cap.data(), 4, F, {2, -1, 0, 2});
        bool ok = true;
        for (size_t k = 0; k < F; ++k) {
            ok = ok && floatToBits(cap[k * 4 + 0]) == floatToBits(pb[k * M + 2]);
            ok = ok && floatToBits(cap[k * 4 + 1]) == 0u;
            ok = ok && floatToBits(cap[k * 4 + 2]) == floatToBits(pb[k * M + 0]);
            ok = ok && floatToBits(cap[k * 4 + 3]) == floatToBits(pb[k * M + 2]);
        }
        CHECK(ok, "a custom map with -1 and a repeated source, bit exact");
        std::vector<float> keep(F * 2, 7.f);
        CHECK(throwsInvalid([&] { softwareLoopback(pb.data(), M, keep.data(), 2, F, {0, 3}); }),
              "an entry outside the playback channels is refused");
        CHECK(throwsInvalid([&] { softwareLoopback(pb.data(), M, keep.data(), 2, F, {0, -2}); }),
              "an entry below -1 is refused");
        CHECK(throwsInvalid([&] { softwareLoopback(pb.data(), M, keep.data(), 2, F, {0}); }),
              "a map of the wrong length is refused");
        bool untouched = true;
        for (float x : keep) untouched = untouched && x == 7.f;
        CHECK(untouched, "a refused map writes nothing");
    }
}

// ---------------------------------------------------------------------------
// 12. Underrun and drop
// ---------------------------------------------------------------------------
void test_underrun_drop() {
    std::printf("[underrun_drop]\n");
    {
        RoutingConfig c = baseCfg(1, 1); c.device_rate_hz = 1000;
        PassThroughEntry p; p.capture_ch = 0; p.playback_ch = 0; p.delay_samples = 0;
        c.pass_through = {p};
        Router r(c);
        std::vector<float> in(100);
        for (size_t i = 0; i < in.size(); ++i) in[i] = static_cast<float>(i + 1);
        r.capture(in.data(), 100);
        r.beginPlayback(150);
        std::vector<float> out(150);
        r.endPlayback(out.data());
        bool ok = true;
        for (size_t i = 0; i < 100; ++i) ok = ok && out[i] == in[i];
        for (size_t i = 100; i < 150; ++i) ok = ok && floatToBits(out[i]) == 0u;
        CHECK(ok, "playback asking for more than was captured: the delivered samples, then +0.0");
        CHECK(r.passThroughStats(0).underrun_samples == 50 && r.passThroughStats(0).fill == 0,
              "the 50 missing samples are counted as underrun");
    }
    {
        RoutingConfig c = baseCfg(1, 1); c.device_rate_hz = 1000;
        PassThroughEntry p; p.capture_ch = 0; p.playback_ch = 0; p.delay_samples = 10;
        c.pass_through = {p};
        Router r(c);
        std::vector<float> in(2000, 0.5f);
        r.capture(in.data(), 700);
        r.capture(in.data(), 1300);
        const PassThroughStats& s = r.passThroughStats(0);
        CHECK(s.dropped_samples == 1000 && s.fill == 1010,
              "capture running ahead: 1010 samples kept (delay + one second), 1000 dropped, exactly");
        r.beginPlayback(10);
        std::vector<float> out(10);
        r.endPlayback(out.data());
        CHECK(r.passThroughStats(0).underrun_samples == 0 && r.passThroughStats(0).fill == 1000,
              "playing from the backlog is not an underrun");
        r.resetStats();
        CHECK(r.passThroughStats(0).dropped_samples == 0 && r.passThroughStats(0).fill == 1000,
              "resetStats clears the counters and keeps the fill");
    }
}

// ---------------------------------------------------------------------------
// 13. hw_audio: whole-frame ring copies, the stub, the null backend
// ---------------------------------------------------------------------------
void test_hw_frames() {
    std::printf("[hw_audio_frames]\n");
    {
        RingBuffer ring(10);   // 10 floats
        std::vector<float> in(15);
        for (size_t i = 0; i < in.size(); ++i) in[i] = static_cast<float>(i);
        const size_t w = ringWriteWholeFrames(ring, in.data(), 5, 3);
        CHECK(w == 3 && ring.available() == 9, "5 frames of 3 into room for 10 floats: 3 whole frames written, 2 dropped");
        CHECK(ringWriteWholeFrames(ring, in.data(), 1, 3) == 0 && ring.available() == 9,
              "no room for a whole frame: nothing is written, not even a part");
        std::vector<float> out(15, -1.f);
        const size_t r = ringReadWholeFrames(ring, out.data(), 5, 3);
        bool ok = r == 3;
        for (size_t i = 0; i < 9; ++i) ok = ok && out[i] == static_cast<float>(i);
        for (size_t i = 9; i < 15; ++i) ok = ok && floatToBits(out[i]) == 0u;
        CHECK(ok && ring.available() == 0, "playback side: 3 frames read in order, the missing 2 frames zero-filled whole");
        CHECK(ringWriteWholeFrames(ring, in.data(), 0, 3) == 0 && ringWriteWholeFrames(ring, in.data(), 2, 0) == 0 &&
              ringReadWholeFrames(ring, out.data(), 2, 0) == 0, "zero frames or zero channels move nothing");
    }
    {
        // A ring whose capacity is not a multiple of the frame size keeps frames whole across wraparound.
        RingBuffer ring(10);
        float seq = 0.f;
        float expect = 0.f;
        bool ok = true;
        for (int round = 0; round < 50; ++round) {
            float in[12];
            for (float& x : in) x = seq++;
            const size_t w = ringWriteWholeFrames(ring, in, 4, 3);
            seq -= static_cast<float>((4 - w) * 3);   // the dropped frames are not part of the stream
            float out[6];
            const size_t r = ringReadWholeFrames(ring, out, 2, 3);
            for (size_t i = 0; i < r * 3; ++i) { ok = ok && out[i] == expect; expect += 1.f; }
        }
        CHECK(ok && ring.available() % 3 == 0, "frames stay whole and in order across ring wraparound");
    }
#ifndef GW_ENABLE_AUDIO
    {
        HWAudioDevice dev;
        RingBuffer a(100), b(100);
        HWAudioConfig cfg; cfg.capture_channels = 2; cfg.playback_channels = 2;
        CHECK(!dev.startDuplexChannels(a, b, cfg) &&
              dev.lastError() == "Hardware audio is not compiled into this build.",
              "stub: startDuplexChannels fails with its sentence");
        CHECK(dev.actualCaptureChannels() == 0, "stub: no capture channels");
    }
#else
    {
        HWAudioDevice dev;
        RingBuffer a(100), b(100);
        HWAudioConfig cfg; cfg.capture_channels = 0; cfg.playback_channels = 2;
        CHECK(!dev.startDuplexChannels(a, b, cfg) &&
              dev.lastError() == "The device must have between 1 and 32 capture channels and between 1 and 32 "
                                 "playback channels (asked for 0 and 2).",
              "a capture count of 0 is refused with its sentence, before any device is touched");
        cfg.capture_channels = 2; cfg.playback_channels = 33;
        CHECK(!dev.startDuplexChannels(a, b, cfg) &&
              dev.lastError() == "The device must have between 1 and 32 capture channels and between 1 and 32 "
                                 "playback channels (asked for 2 and 33).",
              "a playback count of 33 is refused with its sentence");
        CHECK(dev.actualCaptureChannels() == 0 && !dev.isRunning(), "nothing is running after a refusal");
    }
    {
        // Null backend: no audio goes anywhere and nothing is recorded.
        HWAudioDevice dev;
        const bool have = dev.initNullBackend();
        CHECK(have, "miniaudio's null backend initializes");
        if (have) {
            const uint32_t CAP = 4, PB = 3, frames = 4800;
            RingBuffer playback(static_cast<size_t>(PB) * frames);
            RingBuffer capture(static_cast<size_t>(CAP) * 1000);   // 1000 frames: it will overflow while we wait
            std::vector<float> pat(static_cast<size_t>(PB) * frames);
            for (size_t i = 0; i < pat.size(); ++i) pat[i] = 0.001f * static_cast<float>(i % 97);
            const size_t put = ringWriteWholeFrames(playback, pat.data(), frames, PB);
            HWAudioConfig cfg;
            cfg.sample_rate = 48000; cfg.buffer_frames = 480;
            cfg.capture_channels = CAP; cfg.playback_channels = PB;
            const bool started = dev.startDuplexChannels(playback, capture, cfg);
            CHECK(put == frames && started && dev.lastError().empty(), "null device: duplex start with 4 capture and 3 playback channels");
            if (started) {
                CHECK(dev.actualCaptureChannels() == CAP && dev.actualPlaybackChannels() == PB,
                      "the channel counts read back are the ones asked for");
                const auto t0 = std::chrono::steady_clock::now();
                auto waited = [&](auto&& cond) {
                    while (!cond()) {
                        if (std::chrono::steady_clock::now() - t0 > std::chrono::seconds(20)) return false;
                        std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    }
                    return true;
                };
                const bool drained = waited([&] { return playback.available() < static_cast<size_t>(PB) * 480; });
                const bool overran = waited([&] { return dev.captureOverrunFrames() > 0; });
                CHECK(drained, "the device callback consumed the playback ring");
                CHECK(overran && dev.captureOverrunEvents() >= 1,
                      "with nobody reading, the capture ring overflows and the dropped frames are counted");
                dev.stop();
                CHECK(playback.available() % PB == 0, "the playback ring was read in whole frames");
                CHECK(capture.available() % CAP == 0 && capture.available() > 0, "the capture ring holds whole frames");
                std::vector<float> got(capture.available());
                capture.read(got.data(), got.size());
                bool silent = true;
                for (float x : got) silent = silent && floatToBits(x) == 0u;
                CHECK(silent, "the null backend captured silence, delivered without mixing");
                CHECK(dev.actualCaptureChannels() == 0, "stopped: no capture channels");
            }
        }
    }
#endif
}

} // anonymous

int main() {
    test_route_text();
    test_validate();
    test_deinterleave();
    test_pass_through_exact();
    test_pass_through_with_carrier();
    test_pass_shift();
    test_summing();
    test_full_scale();
    test_iq_receive();
    test_iq_dc_carrier();
    test_loopback();
    test_underrun_drop();
    test_hw_frames();
    std::printf("\nrouting_test: %d passed, %d failed\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
