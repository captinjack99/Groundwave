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
#include "band_plan.hpp"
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
    // Seeded start: a constant offset present from the first sample is gone from the first
    // sample on (the one-pole blocker it replaces started at zero and passed the whole offset,
    // decaying over its time constant).
    {
        IqRun run(iqCfg(false, 5.0));
        auto o = run.feed(48000, [](size_t) { return std::make_pair(0.3f, -0.2f); });
        float worst = 0.f;
        for (const ComplexSample& v : o) worst = std::max(worst, std::max(std::fabs(v.real()), std::fabs(v.imag())));
        std::printf("    constant (0.3, -0.2) from sample 0: largest output %.3e\n", worst);
        CHECK(worst < 1e-6f, "seeded tracker: a constant offset from sample 0 leaves nothing in the output");
    }
    // The cutoff of a pair: the smallest positive entry of its carriers, else the default.
    {
        auto cutoffOf = [&](std::vector<double> by_carrier, double dflt, size_t carrier) {
            RoutingConfig c = baseCfg(2, 2);
            c.carriers = {iqCarrier(0, 1, 0, 1), iqCarrier(0, 1, 0, 1)};
            c.iq_dc_cutoff_hz = dflt;
            c.iq_dc_cutoff_by_carrier = std::move(by_carrier);
            return Router(c).iqDcCutoffHz(carrier);
        };
        CHECK(cutoffOf({}, 2.0, 0) == 2.0, "no per-carrier entries: the pair default");
        CHECK(cutoffOf({0.0, 3.0}, 2.0, 0) == 3.0, "one carrier asks 3 Hz, the other nothing: 3 Hz");
        CHECK(cutoffOf({4.0, 3.0}, 2.0, 1) == 3.0, "two carriers ask 4 Hz and 3 Hz: the smaller, for both");
        CHECK(cutoffOf({0.0, 0.0}, 2.0, 0) == 2.0, "both ask nothing: the pair default");
        CHECK(cutoffOf({0.0, 0.0}, 0.0, 0) == 0.0, "both ask nothing and the default is 0: tracker off");
        CHECK(cutoffOf({6.0, 0.0}, 0.0, 0) == 6.0, "an entry turns the tracker on when the default is 0");
        CHECK(RoutingConfig().iq_dc_cutoff_hz == kIqDcDefaultCutoffHz && kIqDcDefaultCutoffHz == 2.0, "the pair default is 2 Hz");
        RoutingConfig real = baseCfg(1, 1);
        real.carriers = {};
        CHECK(Router(real).iqDcCutoffHz(0) == 0.0, "no such carrier: 0");
        RoutingConfig bad = baseCfg(2, 2);
        bad.carriers = {iqCarrier(0, 1, 0, 1)};
        bad.iq_dc_cutoff_by_carrier = {1.0, 2.0};
        const std::string w1 = validateRouting(bad);
        std::printf("    sentence: %s\n", w1.c_str());
        CHECK(w1.find("name 2 carriers; the routing has 1") != std::string::npos, "cutoffs for the wrong number of carriers are refused with a sentence");
        bad.iq_dc_cutoff_by_carrier = {-1.0};
        CHECK(validateRouting(bad).find("must be 0 or a positive number") != std::string::npos, "a negative cutoff is refused");
        bad.iq_dc_cutoff_by_carrier = {std::nan("")};
        CHECK(!validateRouting(bad).empty(), "a NaN cutoff is refused");
    }
    // The tracker and the frozen balance. The tracker is not frozen with the balance: with the
    // balance held, a DC step is still followed, the balance's correction stays constant, and
    // the output is that correction applied to what the tracker alone gives. Router A has the
    // balance (frozen after 20 s), router B the same tracker with the balance off; both get the
    // same input. After the freeze A = M B for one constant matrix M = [a 0; b g], which is fitted
    // on the first half of 10 s and must hold on the second half, with the step in between.
    {
        RoutingConfig ca = baseCfg(2, 2);
        ca.carriers = {iqCarrier(0, 1, 0, 1)};
        ca.iq_dc_cutoff_hz = 5.0;
        ca.iq_balance = true;
        RoutingConfig cb = ca;
        cb.iq_balance = false;
        IqRun A(ca), B(cb);
        auto gen = [&](size_t k) {
            const std::pair<float, float> p = imbalanced(0.3, 1000.0 + 500.0 * std::sin(1e-4 * static_cast<double>(k)), eps, phi)(k);
            const float dc = k >= 25 * 48000 ? 0.4f : 0.1f;   // the step comes 5 s after the freeze
            return std::make_pair(p.first + dc, p.second - 0.5f * dc);
        };
        A.feed(20 * 48000, gen);
        B.feed(20 * 48000, gen);
        A.r.freezeIqBalance(0, true);
        const size_t n = 10 * 48000;
        auto oa = A.feed(n, gen);
        auto ob = B.feed(n, gen);
        // Least squares: oa.re = a ob.re; oa.im = b ob.re + g ob.im, over the first 3 s.
        const size_t m = 3 * 48000;
        double srr = 0, sri = 0, sii = 0, sar = 0, sbr = 0, sbi = 0;
        for (size_t k = 0; k < m; ++k) {
            const double xr = ob[k].real(), xi = ob[k].imag();
            srr += xr * xr; sri += xr * xi; sii += xi * xi;
            sar += static_cast<double>(oa[k].real()) * xr;
            sbr += static_cast<double>(oa[k].imag()) * xr;
            sbi += static_cast<double>(oa[k].imag()) * xi;
        }
        const double fa = sar / srr;
        const double det = srr * sii - sri * sri;
        const double fb = (sbr * sii - sbi * sri) / det;
        const double fg = (srr * sbi - sri * sbr) / det;
        double worst = 0.0, peak = 0.0;
        for (size_t k = 0; k < n; ++k) {
            const double ei = fa * ob[k].real();
            const double eq = fb * ob[k].real() + fg * ob[k].imag();
            worst = std::max(worst, std::max(std::fabs(oa[k].real() - ei), std::fabs(oa[k].imag() - eq)));
            peak = std::max(peak, static_cast<double>(std::fabs(ob[k].real())));
        }
        std::complex<double> mean(0, 0);
        for (size_t k = n - 48000; k < n; ++k) mean += std::complex<double>(ob[k].real(), ob[k].imag());
        mean /= 48000.0;
        std::printf("    frozen balance with the tracker running: a %.5f b %.5f g %.5f, largest deviation of A from M B over 10 s (step included) %.2e, DC left after 5 s %.2e\n",
                    fa, fb, fg, worst, std::abs(mean));
        CHECK(std::fabs(fa - 1.0) > 1e-4 || std::fabs(fg - 1.0) > 1e-4 || std::fabs(fb) > 1e-4, "the frozen correction is not the identity");
        CHECK(worst < 1e-4 * peak, "frozen balance: the output is one constant matrix applied to the tracker's output, across the DC step");
        CHECK(std::abs(mean) < 5e-3, "the tracker follows a DC step of 0.3 while the balance is frozen (under 5e-3 left after 5 s at 5 Hz)");
    }
}

// ---------------------------------------------------------------------------
// 10. An I/Q OFDM carrier through the router with the DC tracker on
// ---------------------------------------------------------------------------

// The band of an I/Q carrier that straddles 0 Hz (the SSB plan at complex baseband:
// FFT 256, cyclic prefix 1/8 = 32 samples, subcarriers -38..-1 and 1..38, the DC bin
// unused as derivePlan leaves it) is sent through CarrierTx, a carrier offset of 0.3
// subcarrier (the receiver's rotation moves a DC off bin 0), noise, a DC, the router's
// I/Q receive path (balance off, so the tracker is the only change), and CarrierRx.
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
    size_t lost() const { return cw - ok; }
};

enum class DcScn { None, Constant, Step, Drift02, Drift002 };

// FFT 256 at `rate` (8000: spacing 31.25 Hz, 16000: 62.5 Hz). The DC has the signal's
// total power; the step is -6 dB of the DC amplitude (half of it, added at the middle of
// the run); a drift swings the DC by 30 % at 0.2 Hz or 0.02 Hz. `fc_hz` is the tracker's
// cutoff, 0 for none.
//
// `off_sc` is the carrier offset in subcarriers. `null_index` is the carrier index that
// sits at the pair's 0 Hz: 0 for the carrier centered on the pair (the layout above);
// another value moves both runs and the null with it (runs null_index-38..null_index-1
// and null_index+1..null_index+38), and the signal is rotated by -null_index spacings
// on the way in and back on the way out, as a carrier mixed down from a center
// frequency would be.
DcLink dcLink(double fc_hz, Modulation m, FECRate r, double esn0_db, DcScn scn,
              uint32_t rate, size_t nframes, uint32_t seeds, double off_sc = 0.3, int null_index = 0) {
    DcLink res;
    const int qm = linkMode(m, r);
    if (qm < 0) { std::printf("    link mode missing\n"); ++g_failed; return res; }
    for (uint32_t sd = 1; sd <= seeds; ++sd) {
        OFDMParams o;
        o.fft_size = 256; o.sample_rate = rate; o.cp_samples = 32;
        CarrierRun a; a.first_freq = null_index - 38; a.count = 38;
        CarrierRun b; b.first_freq = null_index + 1; b.count = 38;
        o.explicit_runs = {a, b};
        CarrierModes modes;
        modes.declared = {static_cast<uint8_t>(qm)};
        CarrierLinkConfig cfg = makeCarrierLinkConfig(o, modes);
        cfg.tx_mode = static_cast<uint8_t>(qm);
        const std::string why = validateCarrierLinkConfig(cfg);
        if (!why.empty()) { std::printf("    config refused: %s\n", why.c_str()); ++g_failed; return res; }
        CarrierTx tx(cfg);
        std::mt19937 rng(0x7EC10000u + sd);
        ComplexBuf x;
        for (size_t f = 0; f < nframes; ++f) {
            while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 64) {
                std::vector<uint8_t> d(120);
                for (auto& v : d) v = static_cast<uint8_t>(rng());
                tx.push(0, d.data(), d.size());
            }
            tx.emitFrame(x);
        }
        // Noise for a data-cell Es/N0, the convention of carrier_link_test_common.hpp.
        const SubcarrierAllocation al = computeAllocation(cfg.ofdm);
        const double g = std::pow(10.0, cfg.ofdm.pilot_boost_db / 10.0);
        const double carriers = static_cast<double>(al.dataCount()) + g * static_cast<double>(al.pilotCount());
        const double ds = static_cast<double>(levelScales(cfg.ofdm, al).data);
        const double n = static_cast<double>(cfg.ofdm.fft_size);
        const double sigma2 = ds * ds * carriers / (n * n) * n / (carriers * std::pow(10.0, esn0_db / 10.0));
        double ps = 0.0;
        for (const auto& v : x) ps += std::norm(std::complex<double>(v.real(), v.imag()));
        ps /= static_cast<double>(x.size());
        const double dc_amp = scn == DcScn::None ? 0.0 : std::sqrt(ps);
        const std::complex<double> dc0 = std::polar(dc_amp, 0.7);
        const std::complex<double> step = std::polar(0.5 * dc_amp, 2.1);
        std::mt19937 nr(0x5EED8000u + sd);
        std::normal_distribution<double> nd(0.0, std::sqrt(sigma2 / 2.0));
        const double w = 2.0 * M_PI * (off_sc - static_cast<double>(null_index)) / 256.0;
        const double w_back = 2.0 * M_PI * static_cast<double>(null_index) / 256.0;
        std::vector<std::complex<double>> z(x.size());
        double peak = 0.0;
        for (size_t i = 0; i < x.size(); ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(rate);
            std::complex<double> dc = dc0;
            if (scn == DcScn::Drift02) dc *= 1.0 + 0.3 * std::sin(2.0 * M_PI * 0.2 * t);
            if (scn == DcScn::Drift002) dc *= 1.0 + 0.3 * std::sin(2.0 * M_PI * 0.02 * t);
            if (scn == DcScn::Step && i >= x.size() / 2) dc += step;
            z[i] = std::complex<double>(x[i].real(), x[i].imag()) * std::polar(1.0, w * static_cast<double>(i)) +
                   std::complex<double>(nd(nr), nd(nr)) + dc;
            peak = std::max(peak, std::max(std::fabs(z[i].real()), std::fabs(z[i].imag())));
        }
        const float sc = static_cast<float>(0.5 / peak);
        RoutingConfig rc = baseCfg(2, 2);
        rc.device_rate_hz = rate;
        rc.carriers = {iqCarrier(0, 1, 0, 1)};
        rc.iq_balance = false;
        rc.iq_dc_cutoff_hz = 0.0;
        rc.iq_dc_cutoff_by_carrier = {fc_hz};
        Router router(rc);
        CarrierRx rx(cfg);
        const size_t T = rate / 20;
        std::vector<float> in(2 * T);
        ComplexBuf out(T);
        for (size_t i = 0; i < z.size(); i += T) {
            const size_t F = std::min(T, z.size() - i);
            for (size_t k = 0; k < F; ++k) {
                in[2 * k] = static_cast<float>(z[i + k].real()) * sc;
                in[2 * k + 1] = static_cast<float>(z[i + k].imag()) * sc;
            }
            router.capture(in.data(), F);
            const ComplexSample* y = router.rxIQ(0);
            for (size_t k = 0; k < F; ++k) {
                std::complex<double> v(y[k].real() / sc, y[k].imag() / sc);
                if (null_index != 0) v *= std::polar(1.0, w_back * static_cast<double>(i + k));
                out[k] = ComplexSample(static_cast<float>(v.real()), static_cast<float>(v.imag()));
            }
            rx.process(out.data(), F);
            // Only the frames that were sent count; past the end the receiver
            // would read frames of nothing.
            for (const CarrierRxFrame& f : rx.takeFrames()) {
                if (f.superframe * kAirSuperframeFrames + f.counter >= nframes) continue;
                res.cw += f.stream.completed;
                res.ok += f.stream.decoded;
            }
        }
    }
    return res;
}

// The residual the DC tracker leaves of a pair's DC offset at 0 Hz, which the band plan's
// DC keep-out takes as a stated level. The tracker is linear, so each case feeds the DC
// alone (the signal passes through unchanged and only adds the seed's start-up error, which
// the last case measures with a band-limited signal). The DC has the signal's power
// (amplitude 1 against a signal of unit power).
// Random OFDM-like data through a frequency-dependent I/Q imbalance, for the
// balance depth measurement: tones k x 93.75 Hz, k = 12..40, both sides (the
// mirrored pair, or a carrier straddling 0 Hz), a fresh random QPSK point per
// tone every 512 samples. Tone i's quadrature rail has gain 1 + e0 + e1 f/4k
// and phase p0 + p1 f/4k. Returns the 2 x 2 matrix correction of the router's
// balance (probed with the correction frozen) and from it the image
// rejection, power weighted over the tones, in dB.
struct BalanceDepthRun {
    double e0, p0, e1, p1;
    std::vector<double> f;
    std::vector<std::vector<std::complex<double>>> basis;   // 512 samples per tone
    explicit BalanceDepthRun(double e0_, double p0_, double e1_, double p1_, int kmin = 12, int kmax = 40)
        : e0(e0_), p0(p0_), e1(e1_), p1(p1_) {
        for (int k = kmin; k <= kmax; ++k)
            for (int sgn = -1; sgn <= 1; sgn += 2) f.push_back(sgn * k * 93.75);
        for (double fi : f) {
            std::vector<std::complex<double>> b(512);
            for (size_t n = 0; n < 512; ++n) b[n] = std::polar(1.0, 2.0 * M_PI * fi * static_cast<double>(n) / 48000.0);
            basis.push_back(std::move(b));
        }
    }
    double ee(double fi) const { return e0 + e1 * fi / 4000.0; }
    double pp(double fi) const { return p0 + p1 * fi / 4000.0; }
    // Image rejection (dB) of correction C = [[a,0],[b,g]] applied after the imbalance.
    double irrDb(double a, double b, double g) const {
        double s1 = 0.0, s2 = 0.0;
        for (double fi : f) {
            const double e = ee(fi), p = pp(fi);
            const double t11 = a, t12 = 0.0;
            const double t21 = b + g * (1.0 + e) * std::sin(p), t22 = g * (1.0 + e) * std::cos(p);
            const std::complex<double> u(t11, t21), v(t12, t22);
            const std::complex<double> vj = v * std::complex<double>(0.0, -0.5);   // v / (2j)
            const std::complex<double> k1 = u * 0.5 + vj;
            const std::complex<double> k2 = u * 0.5 - vj;
            s1 += std::norm(k1); s2 += std::norm(k2);
        }
        return 10.0 * std::log10(s1 / std::max(s2, 1e-300));
    }
    // Runs `secs` seconds through a Router (balance on, DC tracker off); returns image rejection at each whole second in `at`.
    std::vector<double> run(unsigned seed, const std::vector<size_t>& at) {
        IqRun r(iqCfg(true, 0.0));
        std::mt19937 gen(seed);
        std::uniform_int_distribution<int> u4(0, 3);
        std::vector<std::complex<double>> sym(f.size());
        const double amp = 0.3 / std::sqrt(static_cast<double>(f.size()) / 2.0) * 0.7;
        std::vector<double> out;
        size_t done = 0;
        for (size_t t : at) {
            const size_t count = (t - done) * 48000;
            r.feed(count, [&](size_t n) {
                if (n % 512 == 0)
                    for (auto& c : sym) c = std::polar(1.0, M_PI / 4.0 + u4(gen) * M_PI / 2.0);
                std::complex<double> zi(0, 0);
                double q = 0.0;
                const size_t m = n % 512;
                for (size_t i = 0; i < f.size(); ++i) {
                    const std::complex<double> v = amp * sym[i] * basis[i][m];
                    zi += v;
                    q += (1.0 + ee(f[i])) * (v * std::polar(1.0, pp(f[i]))).imag();
                }
                return std::make_pair(static_cast<float>(zi.real()), static_cast<float>(q));
            });
            done = t;
            // Probe the correction without disturbing it: freeze, two unit samples, release.
            r.r.freezeIqBalance(0, true);
            auto o1 = r.feed(1, [](size_t) { return std::make_pair(1.f, 0.f); });
            auto o2 = r.feed(1, [](size_t) { return std::make_pair(0.f, 1.f); });
            r.r.freezeIqBalance(0, false);
            out.push_back(irrDb(o1[0].real(), o1[0].imag(), o2[0].imag()));
        }
        return out;
    }
};

void test_iq_balance_depth(bool table, bool long_run = false) {
    std::printf("[iq_balance_depth]\n");
    const double deg = M_PI / 180.0;
    struct Case { const char* name; double e0, p0, e1, p1; };
    const std::vector<Case> cases = (table && !long_run)
        ? std::vector<Case>{{"0.5 dB, 3 deg flat", 0.0593, 3 * deg, 0, 0},
                            {"5 %, 3 deg flat", 0.05, 3 * deg, 0, 0},
                            {"1 dB, 10 deg flat", 0.122, 10 * deg, 0, 0},
                            {"0.5 dB, 3 deg + 0.5 %, 0.5 deg per 4 kHz", 0.0593, 3 * deg, 0.005, 0.5 * deg},
                            {"0.5 dB, 3 deg + 1 %, 1 deg per 4 kHz", 0.0593, 3 * deg, 0.01, 1 * deg},
                            {"0.5 dB, 3 deg + 2 %, 2 deg per 4 kHz", 0.0593, 3 * deg, 0.02, 2 * deg}}
        : std::vector<Case>{{"0.5 dB, 3 deg flat", 0.0593, 3 * deg, 0, 0}};
    const std::vector<size_t> at = long_run ? std::vector<size_t>{10, 30, 60, 120, 240}
                                            : table ? std::vector<size_t>{2, 5, 10, 20, 30, 60} : std::vector<size_t>{10, 60};
    const unsigned nseeds = table ? 3 : 2;
    for (const Case& c : cases) {
        BalanceDepthRun bd(c.e0, c.p0, c.e1, c.p1);
        std::vector<std::vector<double>> res;
        for (unsigned sd = 1; sd <= nseeds; ++sd) res.push_back(bd.run(sd, at));
        std::printf("    %s: image rejection (dB), seeds worst..best\n", c.name);
        for (size_t k = 0; k < at.size(); ++k) {
            double lo = 1e9, hi = -1e9;
            for (auto& r : res) { lo = std::min(lo, r[k]); hi = std::max(hi, r[k]); }
            std::printf("      after %2zu s: %.1f .. %.1f\n", at[k], lo, hi);
            if (!table) {
                // Measured through the router on this data (2 seeds, mirrored pair, a flat
                // imbalance of any size: the open-loop estimate is the same whatever the
                // imbalance): 50.2 dB worst at 10 s, 55.3 dB worst at 60 s. The estimator this
                // replaced (closed loop, rate 1e-4) stayed near 45 dB on the same kind of data,
                // so a mirrored 1024-QAM 8/9 pair (48.1 dB) never had its image under the limit.
                // The gates sit 5 dB under the measurement at 10 s and 3 dB at 60 s.
                const bool late = at[k] >= 60;
                CHECK(lo >= (late ? 52.0 : 45.0),
                      late ? "mirrored carriers: image rejection >= 52 dB after 60 s of random data (0.5 dB, 3 degrees)"
                           : "mirrored carriers: image rejection >= 45 dB after 10 s of random data (0.5 dB, 3 degrees)");
            }
        }
    }
}

// One carrier straddling 0 Hz (tones 1..32 x 93.75 Hz on both sides, a 1024-QAM
// grade carrier) through the router with the balance on. With no imbalance the
// estimate's own scatter must not put an image on it: a 2 percent matrix error
// from the first fraction of a second of signal was -34 dB and failed
// 1024-QAM 8/9. With a real imbalance the estimator must still improve it.
void test_iq_balance_straddle() {
    std::printf("[iq_balance_straddle]\n");
    const double deg = M_PI / 180.0;
    const std::vector<size_t> at = {1, 2, 5, 60};
    double worst_clean_early = 1e9, worst_clean_late = 1e9;
    for (unsigned sd = 1; sd <= 3; ++sd) {
        BalanceDepthRun bd(0.0, 0.0, 0.0, 0.0, 1, 32);
        const std::vector<double> r = bd.run(sd, at);
        for (size_t k = 0; k < at.size(); ++k) std::printf("    no imbalance, seed %u, after %zu s: image rejection %.1f dB\n", sd, at[k], r[k]);
        worst_clean_early = std::min({worst_clean_early, r[0], r[1], r[2]});
        worst_clean_late = std::min(worst_clean_late, r[3]);
    }
    CHECK(worst_clean_early >= 55.0, "straddling carrier, no imbalance: image rejection >= 55 dB from the first second on");
    CHECK(worst_clean_late >= 55.0, "straddling carrier, no imbalance: image rejection >= 55 dB after 60 s");
    double worst_bad = 1e9;
    for (unsigned sd = 1; sd <= 3; ++sd) {
        BalanceDepthRun bd(0.0593, 3 * deg, 0.0, 0.0, 1, 32);
        const double before = bd.irrDb(1.0, 0.0, 1.0);
        const std::vector<double> r = bd.run(sd, {10, 60});
        for (size_t k = 0; k < 2; ++k) std::printf("    0.5 dB, 3 deg, seed %u: %.1f dB uncorrected, %.1f dB after %s\n", sd, before, r[k], k ? "60 s" : "10 s");
        worst_bad = std::min(worst_bad, std::min(r[0], r[1]));
        CHECK(r[0] > before + 10.0, "straddling carrier, 0.5 dB and 3 degrees: improved by at least 10 dB after 10 s");
    }
    CHECK(worst_bad >= 45.0, "straddling carrier, 0.5 dB and 3 degrees: image rejection >= 45 dB from 10 s on");
}

void test_iq_dc_residual() {
    std::printf("[iq_dc_residual]\n");
    const double fs = 48000.0;
    const double ds[] = {31.25, 93.75, 187.5, 1000.0, 2000.0};
    std::printf("    d_Hz   cutoff_Hz  drift_resid_dB  model_dB  step_-40dB_ms  step_-60dB_ms  seed_dB  seed_-40dB_ms  seed_-60dB_ms\n");
    for (double d : ds) {
        const double fc = iqDcTrackerCutoffHz(d);
        // Drift: DC (1 + 0.3 sin(2 pi 0.2 t)) on I. Residual power over t in [10 s, 20 s].
        double drift_db = 0.0;
        {
            IqRun run(iqCfg(false, fc));
            const size_t n = static_cast<size_t>(20.0 * fs);
            auto out = run.feed(n, [&](size_t k) {
                const double a = 1.0 + 0.3 * std::sin(2.0 * M_PI * 0.2 * static_cast<double>(k) / fs);
                return std::make_pair(static_cast<float>(a), 0.f);
            });
            double e = 0.0; size_t m = 0;
            for (size_t k = static_cast<size_t>(10.0 * fs); k < n; ++k) { e += std::norm(out[k]); ++m; }
            drift_db = 10.0 * std::log10(e / static_cast<double>(m));
        }
        const double model_db = 20.0 * std::log10(2.0 * 0.3 * 0.2 / fc);
        // Step: DC 1 for 0.5 s, then 0.5 (a -6 dB step). Time after the step to fall under -40 and -60 dB
        // (re the signal's power), counting from the last sample above each level.
        double t40 = 0.0, t60 = 0.0;
        {
            IqRun run(iqCfg(false, fc));
            const size_t n0 = static_cast<size_t>(0.5 * fs), n = n0 + static_cast<size_t>(1.5 * fs);
            auto out = run.feed(n, [&](size_t k) { return std::make_pair(k < n0 ? 1.f : 0.5f, 0.f); });
            size_t last40 = n0, last60 = n0;
            for (size_t k = n0; k < n; ++k) {
                const double db = 10.0 * std::log10(std::norm(out[k]) + 1e-30);
                if (db > -40.0) last40 = k;
                if (db > -60.0) last60 = k;
            }
            t40 = 1000.0 * static_cast<double>(last40 - n0) / fs;
            t60 = 1000.0 * static_cast<double>(last60 - n0) / fs;
        }
        // Seed: the tracker starts at the mean of the first block (480 samples) of a signal of
        // unit power with energy only at the used subcarriers (|f| >= d, 31.25 Hz apart, to
        // 8 kHz), no DC. That mean is the seed's error; it decays as (1 + x) exp(-x), x = 2 pi
        // fc t. Time to fall under -40 and -60 dB re the signal's power, from that start.
        double seed_db = 0.0, s40 = 0.0, s60 = 0.0;
        {
            std::mt19937 rng(7);
            std::uniform_real_distribution<double> u(0.0, 2.0 * M_PI);
            std::vector<double> f, ph;
            for (double x = d; x <= 8000.0; x += 31.25) { f.push_back(x); ph.push_back(u(rng)); f.push_back(-x); ph.push_back(u(rng)); }
            const double amp = 1.0 / std::sqrt(static_cast<double>(f.size()));
            std::complex<double> m(0.0, 0.0);
            for (size_t k = 0; k < 480; ++k) {
                const double tt = static_cast<double>(k) / fs;
                for (size_t q = 0; q < f.size(); ++q) m += amp * std::polar(1.0, 2.0 * M_PI * f[q] * tt + ph[q]);
            }
            m /= 480.0;
            seed_db = 10.0 * std::log10(std::norm(m));
            auto settle = [&](double limit_db) {
                for (double x = 0.0; x < 60.0; x += 0.01)
                    if (seed_db + 20.0 * std::log10((1.0 + x) * std::exp(-x)) < limit_db) return 1000.0 * x / (2.0 * M_PI * fc);
                return -1.0;
            };
            s40 = settle(-40.0);
            s60 = settle(-60.0);
        }
        std::printf("    %7.2f %9.3f %12.1f %10.1f %12.1f %14.1f %9.1f %12.1f %13.1f\n", d, fc, drift_db, model_db, t40, t60, seed_db, s40, s60);
        // The model is the peak of the residual; the measured power is its mean, 3.01 dB under.
        CHECK(std::fabs(drift_db - (model_db - 3.01)) < 0.5, "the drift residual power is the peak model (2 x 0.3 x 0.2 Hz / cutoff) less 3 dB, within 0.5 dB");
        // The stated level is the peak model plus the planner's 6 dB margin (old: no margin, 3 dB over the mean).
        CHECK(std::fabs(iqDcResidualRelDb(d) - (model_db + 6.0)) < 1e-9, "the stated residual level is the peak model plus the 6 dB margin");
        CHECK(drift_db <= iqDcResidualRelDb(d) - 8.9, "the measured mean power is at least 8.9 dB under the stated level (3 dB peak-to-mean, 6 dB margin)");
    }
}

void test_iq_dc_carrier() {
    std::printf("[iq_dc_carrier]\n");
    // The cutoff rule: one eighth of the nearest used subcarrier's distance from 0 Hz.
    CHECK(std::fabs(iqDcTrackerCutoffHz(31.25) - 3.90625) < 1e-12, "the tracker cutoff for a nearest subcarrier at 31.25 Hz is 3.90625 Hz");
    CHECK(std::fabs(iqDcTrackerCutoffHz(62.5) - 7.8125) < 1e-12, "the tracker cutoff for a nearest subcarrier at 62.5 Hz is 7.8125 Hz");
    CHECK(iqDcTrackerCutoffHz(0.0) == 0.0 && iqDcTrackerCutoffHz(-5.0) == 0.0, "no used subcarrier distance: no cutoff");

    // Old gate (one-pole blocker, 3 seeds of 20 frames, 1024-QAM 8/9 at 45 dB, no DC but the
    // blocker's own tail): cutoff at most 0.1 x the nearest subcarrier's distance (3.125 Hz at
    // 31.25 Hz); 5 Hz and above lost codewords. Replaced because that rule treated the removal
    // of the nearest subcarriers as noise, but it is a fixed response the channel estimator
    // absorbs; what limits the cutoff from below is following a DC that moves.
    // New gate: the second-order seeded tracker at fc = d/8, each cell against the same link with
    // no DC and no tracker. Measured (6 seeds x 50 frames, 1200 codewords per cell): 0 lost in
    // every cell but the -6 dB step at 62.5 Hz with 1024-QAM (13 of 1200); with the pilot signs
    // the step cells of 4096-QAM carry a cost too (see the gate below).
    struct Mode { const char* name; Modulation m; FECRate r; double esn0; };
    const Mode modes[] = {{"1024-QAM 8/9 at 45 dB", Modulation::QAM1024, FECRate::Rate_8_9, 45.0},
                          {"4096-QAM 9/10 at 52 dB", Modulation::QAM4096, FECRate::Rate_9_10, 52.0}};
    struct Scn { const char* name; DcScn s; };
    const Scn scns[] = {{"constant DC", DcScn::Constant}, {"-6 dB step", DcScn::Step},
                        {"30 % drift at 0.2 Hz", DcScn::Drift02}, {"30 % drift at 0.02 Hz", DcScn::Drift002}};
    const uint32_t seeds = 6;
    const size_t frames = 20;
    for (double off_sc : {0.3, 0.5})
    for (uint32_t rate : {8000u, 16000u}) {
        const double spacing = static_cast<double>(rate) / 256.0;
        const double fc = iqDcTrackerCutoffHz(spacing);   // the nearest used subcarrier is one spacing away
        for (const Mode& md : modes) {
            const DcLink ref = dcLink(0.0, md.m, md.r, md.esn0, DcScn::None, rate, frames, seeds, off_sc);
            std::printf("    offset %.1f subcarrier, spacing %.2f Hz, %s, fc = %.5f Hz: reference (no DC, no tracker) lost %zu of %zu\n",
                        off_sc, spacing, md.name, fc, ref.lost(), ref.cw);
            CHECK(ref.cw >= 400 && ref.lost() == 0, "the link with no DC and no tracker loses no codeword");
            for (const Scn& sc : scns) {
                const DcLink l = dcLink(fc, md.m, md.r, md.esn0, sc.s, rate, frames, seeds, off_sc);
                std::printf("      %-22s lost %3zu of %zu (%.1f %%)\n", sc.name, l.lost(), l.cw,
                            100.0 * static_cast<double>(l.lost()) / static_cast<double>(std::max<size_t>(l.cw, 1)));
                char msg[240];
                // The cells with a cost of their own. The step at 62.5 Hz with 1024-QAM: 13 of 1200
                // in the 6 x 50 measurement (the same at d/16 and d/4), about three frames around
                // the step. At this size (6 x 20 frames, 480 codewords) the step is a larger
                // share of the run: 12 of 480 at offset 0.3 and 17 at 0.5 (shipped sign seed;
                // 15 and 18 at most over 14 sign seeds), so the gate stays at 4 % (19 of 480).
                // The 1024-QAM step at 31.25 Hz stays exact (0).
                // The 4096-QAM step: the pilots within one subcarrier of the carrier's index 0
                // keep their sign, so the cells that the changing signs made lose up to 102 of
                // 480 under other sign seeds (constant DC, both drifts, the step at 62.5 Hz)
                // now lose none at offset 0.3 under 14 seeds, and none at 0.5 except the step
                // at 31.25 Hz (up to 6 of 480, shipped 3) and the 0.2 Hz drift at 31.25 Hz. Step
                // gate, 4096-QAM: old at most 6 % (28 of 480; before the steady pilots the
                // shipped seed lost 0 at 31.25 Hz and 7 at 62.5 Hz at offset 0.3, other seeds up
                // to 36), new at most 2 % (9 of 480) at 31.25 Hz and none lost at 62.5 Hz
                // (14 sign seeds, both offsets: 6 and 0 at most).
                // The 0.2 Hz drift at 31.25 Hz with 4096-QAM at offset 0.5 loses 11 of 480 (shipped
                // seed; 5 to 14 over 14 seeds, 8 with no pilot signs at all): the carrier offset
                // brings the nearest subcarrier half a spacing closer than the nominal distance
                // the cutoff d/8 is computed from, and the tracker then follows less of the
                // drift. A lower cutoff (0.75 and 0.5 of d/8, which is the cutoff for the worst
                // distance, measured over 4 sign seeds) makes it worse (22 and 139 of 480), so it
                // is gated at 4 % (19 of 480) at offset 0.5 and stays exact at 0.3 (old gate: none
                // lost; that cell was not measured at 0.5).
                // On the stream air interface (1386 codewords a cell) 4096-QAM at 62.5 Hz and
                // offset 0.5 lost one codeword in the step cell or one in each drift cell, by the
                // state of the channel filter: at most 0.5 %.
                // A real loss is far above these: the cutoff checks below lose 90 % and 10 %.
                const bool step_cost = sc.s == DcScn::Step;
                const bool drift_edge = sc.s == DcScn::Drift02 && md.m == Modulation::QAM4096 && rate == 8000u && off_sc > 0.4;
                const bool dense_edge = sc.s != DcScn::Constant && md.m == Modulation::QAM4096 && rate == 16000u && off_sc > 0.4;
                if (step_cost || drift_edge || dense_edge) {
                    // With the receiver's pilot tracker the drifts lose next to
                    // none: with few preambles the 0.2 Hz drift at 31.25 Hz lost
                    // 7 of 1386 under one compiler's draw and none under
                    // another's. The step costs the frame it falls in 2 or 3 codewords
                    // in each run, wherever that is; none only while it falls into
                    // a preamble, as it did here with one before every frame.
                    const double pct = step_cost ? 1.5 : drift_edge ? 1.0 : 0.5;
                    std::snprintf(msg, sizeof msg, "%s at %.2f Hz, offset %.1f, %s, fc = d/8: at most %.1f %% of the codewords lost (its own cost)", md.name, spacing, off_sc, sc.name, pct);
                    CHECK(l.cw >= 400 && static_cast<double>(l.lost()) * 100.0 <= static_cast<double>(l.cw) * pct, msg);
                } else {
                    std::snprintf(msg, sizeof msg, "%s at %.2f Hz, offset %.1f, %s, fc = d/8: no codeword lost against the no-DC reference", md.name, spacing, off_sc, sc.name);
                    CHECK(l.cw >= 400 && l.lost() <= ref.lost(), msg);
                }
            }
        }
    }
    // The gate can fail: far above d/8 the tracker eats the used subcarriers; far below it a
    // moving DC is not followed. Measured (6 x 50): all lost at fc = d/2 (4096-QAM); 793 of 1200
    // at fc = d/32 with the 0.2 Hz drift (4096-QAM, 31.25 Hz).
    {
        const Mode& md = modes[1];
        const double d = 8000.0 / 256.0;
        const DcLink high = dcLink(4.0 * d, md.m, md.r, md.esn0, DcScn::Constant, 8000, frames, seeds);
        std::printf("    4096-QAM, constant DC, fc = 4 d: lost %zu of %zu\n", high.lost(), high.cw);
        CHECK(high.cw >= 400 && high.lost() * 10 >= high.cw * 9, "fc = 4 d: at least 90 % of the codewords lost");
        const DcLink low = dcLink(d / 32.0, md.m, md.r, md.esn0, DcScn::Drift02, 8000, frames, seeds);
        std::printf("    4096-QAM, 0.2 Hz drift, fc = d/32: lost %zu of %zu\n", low.lost(), low.cw);
        CHECK(low.cw >= 400 && low.lost() * 10 >= low.cw, "fc = d/32 against a 0.2 Hz drift: at least 10 % of the codewords lost");
    }
    // The steady pilots can fail too. The rule uses only the carrier's own layout, so a carrier
    // whose null sits at index -60 (runs -98..-61 and -59..-22, mixed so that index -60 is at the
    // pair's 0 Hz) has the same geometry against the tracker, but its flanking pilots are not
    // within one subcarrier of its index 0 and keep the changing sign. At offset 0.5 with the
    // 0.2 Hz drift (4096-QAM, 31.25 Hz, fc = d/8) the shipped sign seed loses 201 of 480, and
    // the other 12 signed seeds measured lose 141 to 474; the centered layout loses 11. A plan
    // that places a band near 0 Hz this way needs the steady list from the plan.
    // Those were measured with a channel read from each symbol's pilots alone. With the
    // receiver's pilot tracker the centered layout loses none of 1386 and this one 33 (2.4 %).
    {
        const Mode& md = modes[1];
        const double d = 8000.0 / 256.0;
        const DcLink shifted = dcLink(iqDcTrackerCutoffHz(d), md.m, md.r, md.esn0, DcScn::Drift02, 8000, frames, seeds, 0.5, -60);
        std::printf("    4096-QAM, 0.2 Hz drift, offset 0.5, null at index -60 (pilots not steady): lost %zu of %zu\n",
                    shifted.lost(), shifted.cw);
        CHECK(shifted.cw >= 400 && shifted.lost() * 100 >= shifted.cw, "pilots beside the pair's 0 Hz that are not steady: at least 1 % of the codewords lost at offset 0.5");
        const DcLink sref = dcLink(0.0, md.m, md.r, md.esn0, DcScn::None, 8000, frames, seeds, 0.5, -60);
        std::printf("    the same layout with no DC and no tracker: lost %zu of %zu\n", sref.lost(), sref.cw);
        CHECK(sref.cw >= 400 && sref.lost() == 0, "the shifted layout with no DC and no tracker loses no codeword");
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
            // Where the hole is: the ring's level less the frames counted since
            // the overrun is what is left in it from before the hole. One, two
            // averaged, and three whole channels take a path each in the callback.
            for (const uint16_t ch : {uint16_t{1}, uint16_t{2}, uint16_t{3}}) {
                const bool whole = ch == 3;
                const size_t width = whole ? ch : 1, size = 9600, left = 4000;
                RingBuffer out(width * 480), in(width * size);
                HWAudioConfig hc;
                hc.sample_rate = 48000; hc.buffer_frames = 480;
                hc.capture_channels = ch; hc.playback_channels = whole ? ch : uint16_t{1};
                bool found = false;
                size_t before = 0;
                if (whole ? dev.startDuplexChannels(out, in, hc) : dev.start(out, in, hc)) {
                    std::vector<float> x(width * size);
                    const auto t1 = std::chrono::steady_clock::now();
                    // A round is void when the ring overflows again before it was looked at three
                    // times. The callback counts its frames before it writes them, so a look in
                    // between finds the hole one callback early, which the engine allows for; it
                    // must never come out late. The latest of the looks counts.
                    while (!found && std::chrono::steady_clock::now() - t1 < std::chrono::seconds(10)) {
                        const uint64_t was = dev.captureOverrunEvents();
                        while (dev.captureOverrunEvents() == was && std::chrono::steady_clock::now() - t1 < std::chrono::seconds(10))
                            std::this_thread::sleep_for(std::chrono::milliseconds(2));
                        in.read(x.data(), width * (size - left));
                        const uint64_t ev = dev.captureOverrunEvents();
                        before = 0;
                        for (int i = 0, looks = 0; i < 40 && !found && dev.captureOverrunEvents() == ev; ++i) {
                            std::this_thread::sleep_for(std::chrono::milliseconds(2));
                            const uint64_t since = dev.captureFramesSinceOverrun();
                            const size_t level = in.available() / width;
                            if (since == 0 || dev.captureFramesSinceOverrun() != since || dev.captureOverrunEvents() != ev) continue;
                            before = std::max(before, level - static_cast<size_t>(since));
                            found  = ++looks == 3;
                        }
                    }
                    dev.stop();
                }
                char m[160];
                std::snprintf(m, sizeof(m), "%d capture channel(s): %zu frames are left from before the hole, %zu by the device's count",
                              static_cast<int>(ch), left, before);
                CHECK(found && before == left, m);
            }
        }
    }
#endif
}

} // anonymous

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "balance") == 0) {
        test_iq_balance_depth(true, argc > 2);
        return 0;
    }
    test_route_text();
    test_validate();
    test_deinterleave();
    test_pass_through_exact();
    test_pass_through_with_carrier();
    test_pass_shift();
    test_summing();
    test_full_scale();
    test_iq_receive();
    test_iq_balance_depth(false);
    test_iq_balance_straddle();
    test_iq_dc_residual();
    test_iq_dc_carrier();
    test_loopback();
    test_underrun_drop();
    test_hw_frames();
    std::printf("\nrouting_test: %d passed, %d failed\n", g_passed, g_failed);
    return g_failed == 0 ? 0 : 1;
}
