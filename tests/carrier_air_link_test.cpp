/**
 * @file carrier_air_link_test.cpp
 * @brief CarrierTx into CarrierRx on the stream air interface: the transmitter
 *        starts in the middle of a superframe, sends a queue of packets, and
 *        runs until framesUntilSent() says that all of it is out. The receiver
 *        finds the first preamble in noise with a carrier offset, is told the
 *        pilot word and the counter, and must deliver every packet, once, in
 *        order, and unchanged.
 *
 * Usage: carrier_air_link_test <plan 0 .. 3>
 */
#include "air_test_signal.hpp"
#include "carrier_link.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
void check(bool ok, const std::string& what) {
    if (!ok) { ++g_failures; std::printf("  FAIL: %s\n", what.c_str()); }
}

LinkPacket packet(uint32_t id) {
    LinkPacket p = airtest::testPacket(id);
    p.stream = static_cast<uint8_t>(id % 7);   // stream 7 is not the caller's
    return p;
}

constexpr uint32_t kFirstFrame = 56;   // a slot of every cadence, 8 frames before the wrap
constexpr size_t   kFilled     = 20;   // frames during which packets are queued
constexpr size_t   kTail       = 3;    // frames after the last byte is out

struct Sent {
    ComplexBuf samples;
    size_t packets = 0, frames = 0, clean = 0;
    double power = 0.0;
};

Sent transmit(const CarrierLinkConfig& cfg, uint8_t mode, const std::string& tag) {
    CarrierTx tx(cfg);
    check(tx.setMode(mode), tag + ": the mode is taken");
    check(tx.restart({3, kFirstFrame}), tag + ": the start is taken");
    Sent s;
    s.clean = 1500;
    s.samples.assign(s.clean, ComplexSample(0.f, 0.f));
    size_t last = 0;
    for (size_t limit = 0; limit < 400; ++limit) {
        if (s.frames < kFilled)
            while (tx.queuedBytes() < 2 * tx.framePayloadBytes() + 400) {
                const LinkPacket p = packet(static_cast<uint32_t>(s.packets));
                if (!tx.push(p.stream, p.data.data(), p.data.size())) { check(false, tag + ": push"); return s; }
                ++s.packets;
            }
        tx.emitFrame(s.samples);
        ++s.frames;
        if (s.frames >= kFilled && tx.queuedBytes() == 0 && tx.framesUntilSent() == 0 && last == 0) last = s.frames;
        if (last != 0 && s.frames >= last + kTail) break;
    }
    check(last != 0, tag + ": the queue is sent within 400 frames");
    for (size_t i = s.clean; i < s.samples.size(); ++i) s.power += std::norm(std::complex<double>(s.samples[i]));
    s.power /= static_cast<double>(s.samples.size() - s.clean);
    return s;
}

struct Got { size_t in_place = 0, total = 0, damaged = 0; };

Got receive(CarrierRx& rx, const ComplexBuf& x, uint8_t word, uint32_t counter) {
    rx.setAcquisitionForTest(word, counter);
    Got g;
    LinkPacket p;
    for (size_t at = 0; at < x.size(); at += 4096) {
        rx.process(x.data() + at, std::min<size_t>(4096, x.size() - at));
        if (rx.stats().locks_lost > 0) break;   // the receiver finds the next preamble by itself, in the same call if it is there
        while (rx.pop(p)) {
            const uint32_t id = airtest::testPacketId(p);
            const LinkPacket ref = packet(id);
            if (p.data != ref.data || p.stream != ref.stream) ++g.damaged;
            if (id == g.total) ++g.in_place;
            ++g.total;
        }
    }
    return g;
}

void link(const airtest::Plan& plan, uint8_t mode) {
    const std::string tag = std::string(plan.name) + " mode " + std::to_string(mode);
    CarrierModes modes;
    modes.declared = {48, 12};
    const CarrierLinkConfig cfg = makeCarrierLinkConfig(plan.p, modes);
    const Sent s = transmit(cfg, mode, tag);

    // Noise for Es/N0 3 dB over the mode's loss point, and 0.2 subcarrier of offset.
    const SubcarrierAllocation a = computeAllocation(plan.p);
    const double active = static_cast<double>(a.data_indices.size() + a.pilot_indices.size());
    const double esn0 = std::pow(10.0, (static_cast<double>(linkModeLossPointDb(mode)) + 3.0) / 10.0);
    const double sigma = std::sqrt(s.power * plan.p.fft_size / (active * esn0) / 2.0);
    std::mt19937 rng(100u + mode);
    std::normal_distribution<double> gauss(0.0, sigma);
    ComplexBuf x(s.samples.size());
    for (size_t i = 0; i < x.size(); ++i) {
        const double turn = 2.0 * 3.14159265358979323846 * std::fmod(0.2 * static_cast<double>(i) / plan.p.fft_size, 1.0);
        const std::complex<double> y = std::complex<double>(s.samples[i]) * std::polar(1.0, turn);
        const double re = gauss(rng), im = gauss(rng);
        x[i] = ComplexSample(static_cast<float>(y.real() + re), static_cast<float>(y.imag() + im));
    }

    CarrierRx rx(cfg);
    const uint8_t word = airWordEncode(mode, 0);
    for (int pass = 0; pass < 2; ++pass) {   // the second one after reset()
        const Got g = receive(rx, x, word, kFirstFrame);
        const std::vector<CarrierRxFrame> f = rx.takeFrames();
        const CarrierRxStats st = rx.stats();
        std::printf("  %s, pass %d: %zu frames sent, packets %zu, received %zu (%zu in place), codewords %llu of %llu\n",
                    tag.c_str(), pass + 1, s.frames, s.packets, g.total, g.in_place,
                    static_cast<unsigned long long>(st.codewords_ok), static_cast<unsigned long long>(st.codewords));
        check(s.packets > 0 && g.in_place == s.packets && g.total == s.packets, tag + ": every packet once, in order");
        check(g.damaged == 0, tag + ": no packet changed");
        check(st.acquisitions == 1 && st.locks_lost == 0, tag + ": one lock");
        check(!f.empty() && f.front().counter == kFirstFrame && f.front().mode == mode, tag + ": the first frame's place");
        check(f.size() + 1 >= s.frames, tag + ": every frame cut, the last one apart");
        rx.reset();
    }
    // Control: the word of the other mode.
    const Got g = receive(rx, x, airWordEncode(mode == 48 ? 12 : 48, 0), kFirstFrame);
    size_t wrong_ok = 0, wrong_frames = 0;
    for (const CarrierRxFrame& f : rx.takeFrames()) {
        if (f.mode == mode) continue;           // cut after the receiver had put itself right
        ++wrong_frames;
        wrong_ok += f.stream.decoded;
    }
    check(g.damaged == 0 && wrong_frames > 0 && wrong_ok == 0, tag + ": control: a wrong word delivers nothing");
}

}  // namespace

int main(int argc, char** argv) {
    const std::vector<airtest::Plan> plans = airtest::measuredPlans();
    if (argc < 2 || std::atoi(argv[1]) < 0 || static_cast<size_t>(std::atoi(argv[1])) >= plans.size()) {
        std::printf("usage: carrier_air_link_test <plan 0 .. %zu>\n", plans.size() - 1);
        return 2;
    }
    const airtest::Plan& plan = plans[static_cast<size_t>(std::atoi(argv[1]))];
    for (const uint8_t mode : {uint8_t{48}, uint8_t{12}}) link(plan, mode);
    std::printf(g_failures == 0 ? "carrier_air_link_test: all checks passed\n" : "carrier_air_link_test: %d checks FAILED\n",
                g_failures);
    return g_failures == 0 ? 0 : 1;
}
