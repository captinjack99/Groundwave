/**
 * @file carrier_rx_change_test.cpp
 * @brief An announced mode change is for the screen: it changes no decoded
 *        sample, the time shown for it is the true one, and the line says what
 *        is coming.
 */
#include "air_test_signal.hpp"
#include "carrier_link.hpp"
#include "opus_codec.hpp"
#include "rx_status.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& what) {
    if (ok) return;
    ++g_failures;
    std::printf("  FAIL: %s\n", what.c_str());
}

constexpr uint8_t  kStream = 1;
constexpr uint32_t kRate = 48000;
constexpr size_t   kOpusFrame = 960;   // 20 ms

struct Shown { double seconds_left; size_t fed; };

struct Outcome {
    std::vector<std::vector<uint8_t>> packets;   ///< of the program, as received
    std::vector<float> samples;                  ///< what they decode to
    std::vector<Shown> shown;                    ///< every pendingChange() that was on
    size_t change_at = 0;                        ///< first sample of the first frame in the new mode
    uint64_t followed = 0;
    int mode_shown = -1;
    bool on_at_end = false;
};

std::vector<std::vector<uint8_t>> program(size_t frames) {
    OpusConfig oc;
    oc.bitrate = 16000;
    oc.dtx = false;
    OpusAudioEncoder enc(oc);
    std::vector<std::vector<uint8_t>> out;
    std::vector<float> pcm(kOpusFrame);
    for (size_t f = 0; f < frames; ++f) {
        for (size_t i = 0; i < kOpusFrame; ++i)
            pcm[i] = 0.3f * static_cast<float>(std::sin(2.0 * 3.14159265358979 * 440.0 *
                                                        static_cast<double>(f * kOpusFrame + i) / kRate));
        std::vector<uint8_t> packet;
        check(enc.encode(pcm.data(), packet), "the program encodes");
        out.push_back(packet);
    }
    return out;
}

/// The same program over the same signal, with one change from `from` to `to`.
Outcome run(const OFDMParams& ofdm, uint8_t from, uint8_t to, bool announced,
            const std::vector<std::vector<uint8_t>>& packets) {
    CarrierModes modes;
    modes.declared = {from, to};
    CarrierLinkConfig cfg = makeCarrierLinkConfig(ofdm, modes);
    cfg.tx_mode = from;
    CarrierTx tx(cfg);
    CarrierRx rx(cfg);
    tx.setAnnounce(announced);

    Outcome o;
    const double fs = static_cast<double>(cfg.ofdm.sample_rate);
    size_t sent = 0, fed = 0, after = 0;
    double due = 0.0;
    for (size_t frame = 0; after < 2 * kAirSuperframeFrames && frame < 2000; ++frame) {
        if (frame == 20) check(tx.setMode(to), "the change is taken");
        due += static_cast<double>(tx.nextFrameSamples()) / fs * (kRate / static_cast<double>(kOpusFrame));
        while (sent < packets.size() && static_cast<double>(sent) < due) {
            tx.push(kStream, packets[sent].data(), packets[sent].size());
            ++sent;
        }
        ComplexBuf x;
        const bool changes = o.change_at == 0 && tx.mode() == to;
        if (changes) o.change_at = fed;
        tx.emitFrame(x);
        if (o.change_at != 0) ++after;
        // In pieces, as a device delivers them.
        for (size_t at = 0; at < x.size();) {
            const size_t n = std::min<size_t>(512, x.size() - at);
            rx.process(x.data() + at, n);
            at += n;
            fed += n;
            const PendingChange p = rx.pendingChange();
            if (p.on) {
                o.shown.push_back({p.seconds_left, fed});
                o.mode_shown = p.mode;
            }
            LinkPacket got;
            while (rx.pop(got))
                if (got.stream == kStream) o.packets.push_back(got.data);
        }
    }
    o.on_at_end = rx.pendingChange().on;
    o.followed = rx.stats().changes_followed;
    check(rx.lastMode().valid && rx.lastMode().mode == to, "the receiver ends in the new mode");
    OpusAudioDecoder dec{OpusConfig{}};
    std::vector<float> pcm;
    for (const auto& p : o.packets) {
        dec.decode(p.data(), p.size(), pcm);
        o.samples.insert(o.samples.end(), pcm.begin(), pcm.end());
    }
    return o;
}

void testScreenOnly() {
    std::printf("[announced or not, the same sound, and the time shown]\n");
    const std::vector<airtest::Plan> plans = airtest::measuredPlans();
    const uint8_t a = static_cast<uint8_t>(linkModeFor(Modulation::QPSK, FECRate::Rate_1_2));
    const uint8_t b = static_cast<uint8_t>(linkModeFor(Modulation::QAM16, FECRate::Rate_3_4));
    const std::vector<std::vector<uint8_t>> packets = program(1500);
    for (const auto& pair : {std::pair<uint8_t, uint8_t>{a, b}, std::pair<uint8_t, uint8_t>{b, a}}) {
        const Outcome told = run(plans[0].p, pair.first, pair.second, true, packets);
        const Outcome silent = run(plans[0].p, pair.first, pair.second, false, packets);
        const double fs = static_cast<double>(plans[0].p.sample_rate);
        check(told.followed == 1 && silent.followed == 0, "one change announced in the one run, none in the other");
        check(!told.shown.empty() && silent.shown.empty(), "the time is shown only for the announced change");
        check(!told.on_at_end, "nothing is coming after the change");
        check(told.mode_shown == pair.second, "the coming mode is named");
        check(!told.samples.empty() && told.samples.size() == silent.samples.size() && told.samples == silent.samples,
              "decoded samples equal bit for bit (" + std::to_string(told.samples.size()) + " and " +
                  std::to_string(silent.samples.size()) + ")");
        double worst = 0.0, longest = 0.0, last = 1e9;
        bool falling = true;
        for (const Shown& s : told.shown) {
            const double truth = (static_cast<double>(told.change_at) - static_cast<double>(s.fed)) / fs;
            worst = std::max(worst, std::fabs(s.seconds_left - std::max(0.0, truth)));
            longest = std::max(longest, s.seconds_left);
            falling = falling && s.seconds_left <= last + 1e-9;
            last = s.seconds_left;
        }
        std::printf("  modes %u to %u: %zu packets, shown from %.2f s, worst error %.3f s\n", pair.first, pair.second,
                    told.packets.size(), longest, worst);
        check(worst <= 0.5, "the time shown is within 0.5 s of the true time");
        check(falling, "the time never counts up");
    }
}

void testLine() {
    std::printf("[the line]\n");
    const uint8_t to = static_cast<uint8_t>(linkModeFor(Modulation::QAM16, FECRate::Rate_3_4));
    const std::string name = linkModeName(to);
    ModemStats s;
    check(modeChangeText(s).empty(), "empty when nothing is coming");
    s.change_mode = to;
    s.change_seconds = 8.2f;
    check(modeChangeText(s) == "Mode changes to " + name + " in 8 s", modeChangeText(s));
    s.change_seconds = 0.2f;
    check(modeChangeText(s) == "Mode changes to " + name + " now", modeChangeText(s));
    s.change_now = true;
    check(modeChangeText(s) == "Now " + name, modeChangeText(s));
    s.change_now = false;
    s.change_seconds = 3.f;
    ModemStats quiet;
    check(modeChangeLines(s, nullptr) == "Mode changes to " + name + " in 3 s", "one carrier is not named");
    check(modeChangeLines(quiet, &s) == "Carrier 2: Mode changes to " + name + " in 3 s", modeChangeLines(quiet, &s));
    check(modeChangeLines(s, &quiet) == "Carrier 1: Mode changes to " + name + " in 3 s", modeChangeLines(s, &quiet));
    s.change_seconds = 125.f;
    check(modeChangeText(s) == "Mode changes to " + name + " in 2 min 5 s", modeChangeText(s));

    // The sender's own line.
    check(txChangeText(s).empty(), "the sender's line is empty when nothing is scheduled");
    s.tx_mode_now       = static_cast<uint8_t>(linkModeFor(Modulation::QPSK, FECRate::Rate_1_2));
    s.tx_change_mode    = to;
    s.tx_change_seconds = 14.f;
    const std::string still = linkModeName(s.tx_mode_now) + ", " + name + " in 14 s";
    check(txChangeText(s) == "Still " + still, txChangeText(s));
    check(txChangeLines(quiet, &s) == "Carrier 2: still " + still, txChangeLines(quiet, &s));
    s.tx_change_then = s.tx_mode_now;
    check(txChangeText(s) == "Still " + still + ", then " + linkModeName(s.tx_mode_now), txChangeText(s));
    s.tx_change_then = -1;
    clearRxReadouts(s);
    check(modeChangeText(s).empty(), "a lost lock takes the line away");
    check(txChangeText(s) == "Still " + still, "and leaves the sender's");
}

} // namespace

int main() {
    testScreenOnly();
    testLine();
    std::printf(g_failures ? "FAILED: %d\n" : "OK\n", g_failures);
    return g_failures ? 1 : 0;
}
