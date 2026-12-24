/**
 * @file config_presets_test.cpp
 * @brief Every factory preset builds a carrier, passes the configuration
 *        checks, and decodes over a noiseless real-IF link with the receiver
 *        tuning in by itself, at the lowest device rate that takes it and at
 *        48 kHz where 48 kHz does.
 */
#include "carrier_link.hpp"
#include "channelizer.hpp"
#include "config_json.hpp"

#include <algorithm>
#include <cstdio>
#include <deque>
#include <memory>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool ok, const std::string& what) {
    if (ok) { ++g_pass; return; }
    ++g_fail;
    std::printf("FAIL: %s\n", what.c_str());
}

constexpr size_t kPacketBytes = 40;
constexpr size_t kPackets     = 6;      // to be received from each link
constexpr size_t kMaxFrames   = 600;

std::vector<uint8_t> packetOf(uint32_t n) {
    std::vector<uint8_t> p(kPacketBytes);
    for (size_t i = 0; i < p.size(); ++i) p[i] = static_cast<uint8_t>(n * 37u + i * 11u + 5u);
    p[0] = static_cast<uint8_t>(n);
    p[1] = static_cast<uint8_t>(n >> 8);
    return p;
}

// Carrier 1 of `st` as a transmitter and a receiver, joined by the two
// converters at the device rate. The receiver starts listening 1.5 frames into
// the transmission.
void decode(const AppState& st, const CarrierPlan& plan, const std::string& what) {
    const int mode = linkModeOf(st.ofdm, st.frame);
    check(mode >= 0, what + ": the preset's mode is a link mode");
    if (mode < 0) return;
    CarrierLinkConfig cfg;
    try {
        cfg = makeCarrierLinkConfig(st.ofdm, CarrierModes{{static_cast<uint8_t>(mode)}});
    } catch (const std::exception& e) {
        check(false, what + ": " + e.what());
        return;
    }
    cfg.tx_mode = static_cast<uint8_t>(mode);

    // A stereo preset: both layers carry voice, and the Side has 12 kb/s or more.
    if (st.frame.layered_mode != 0) {
        const uint8_t layered = static_cast<uint8_t>(mode);
        const CarrierLayeredVoice voice = carrierLayeredVoice(cfg, layered);
        check(voice.fit == CarrierVoiceFit::Fits, what + ": voice fits: " + voice.why);
        check(layerNetBitrate(cfg, layered, 1) >= 12000.0, what + ": the Side has 12 kb/s");
        check(st.stream_configs[0].channels == 2, what + ": the stream has two channels");
    }

    ChannelFilterRequest q;
    q.device_rate_hz        = st.modem.sample_rate;
    q.ofdm_rate_hz          = st.ofdm.sample_rate;
    q.subcarrier_spacing_hz = st.ofdm.subcarrierSpacing();
    q.center_hz             = st.modem.center_freq;
    q.pass_edge_hz          = channelPassEdgeHz(st.ofdm);
    q.acquisition_range_hz  = plan.cfo_acquisition_range_hz;
    q.cp_samples            = st.ofdm.cpLength();
    const ChannelFilterPlan filters = planChannelFilters(q);
    check(filters.ok, what + ": converter: " + filters.refusal);
    if (!filters.ok) return;

    TxChannelizerConfig tc;
    tc.filters              = filters;
    tc.center_hz            = st.modem.center_freq;
    tc.short_period_samples = st.ofdm.fft_size / 4;
    tc.fft_size             = st.ofdm.fft_size;
    TxChannelizer up(tc);
    RxChannelizerConfig rc;
    rc.filters        = filters;
    rc.center_hz      = st.modem.center_freq;
    rc.symbol_samples = st.ofdm.symbolLength();
    RxChannelizer down(rc);

    CarrierTx tx(cfg);
    CarrierRx rx(cfg);
    up.keyUp();

    const size_t join = static_cast<size_t>(1.5 * static_cast<double>(carrierFrameSamples(cfg)) *
                                            static_cast<double>(st.modem.sample_rate) /
                                            static_cast<double>(st.ofdm.sample_rate));
    size_t sent = 0, heard = 0;
    uint32_t next = 0;
    std::deque<std::vector<uint8_t>> expected;
    size_t got = 0, wrong = 0;
    double lock_s = -1.0, first_s = -1.0;
    ComplexBuf frame, baseband;
    std::vector<float> device;
    for (size_t f = 0; f < kMaxFrames && got < kPackets; ++f) {
        while (tx.queuedBytes() < 2 * kPacketBytes) {
            const std::vector<uint8_t> p = packetOf(next++);
            if (!tx.push(0, p.data(), p.size())) break;
            expected.push_back(p);
        }
        frame.clear();
        tx.emitFrame(frame);
        device.clear();
        up.process(frame.data(), frame.size(), device);
        for (size_t i = 0; i < device.size() && got < kPackets; i += 1024) {
            const size_t n = std::min<size_t>(1024, device.size() - i);
            const size_t skip = sent < join ? std::min(n, join - sent) : 0;
            sent += n;
            if (skip == n) continue;
            heard += n - skip;
            baseband.clear();
            down.process(device.data() + i + skip, n - skip, baseband);
            rx.process(baseband.data(), baseband.size());
            const double s = static_cast<double>(heard) / static_cast<double>(st.modem.sample_rate);
            if (lock_s < 0.0 && rx.state() == CarrierRxState::Locked) lock_s = s;
            LinkPacket pkt;
            while (rx.pop(pkt)) {
                if (first_s < 0.0) first_s = s;
                // Packets sent before the receiver could decode are gone.
                while (!expected.empty() && expected.front() != pkt.data) expected.pop_front();
                if (expected.empty()) ++wrong;
                else { expected.pop_front(); ++got; }
            }
        }
    }
    std::printf("  %-36s %9.0f b/s, locked %5.2f s, first packet %5.2f s, %zu packets\n", what.c_str(),
                carrierNetBitrate(cfg, static_cast<uint8_t>(mode)), lock_s, first_s, got);
    check(got >= kPackets && wrong == 0, what + ": packets decoded (" + std::to_string(got) +
                                         " good, " + std::to_string(wrong) + " wrong)");
    check(rx.stats().acquisitions == 1 && rx.stats().locks_lost == 0, what + ": one lock, kept");
}

} // namespace

int main() {
    std::printf("=== factory presets on a noiseless link ===\n");
    const auto base = std::make_unique<AppState>();
    int stereo = 0;
    for (const PresetConfig& p : base->presets) stereo += p.valid && p.frame.layered_mode != 0;
    check(stereo == 3, "three presets of stereo on two layers");
    check(!base->presets[static_cast<size_t>(kCustomPresetSlot)].valid, "the Custom slot is empty");
    for (int slot = 0; slot < static_cast<int>(NUM_PRESETS); ++slot) {
        if (!base->presets[static_cast<size_t>(slot)].valid) continue;
        const std::string name = base->presets[static_cast<size_t>(slot)].getName();
        uint32_t lowest = 0;
        for (const uint32_t rate : supportedSampleRates()) {
            const auto st = std::make_unique<AppState>();
            st->applyPreset(slot);
            st->modem.sample_rate = rate;
            const std::string why = carriersProblem(*st);
            if (!why.empty()) {
                if (rate == 48000) std::printf("  %s at 48000 Hz: refused: %s\n", name.c_str(), why.c_str());
                continue;
            }
            const bool first = lowest == 0;
            if (first) lowest = rate;
            if (!first && rate != 48000) continue;
            const std::string what = name + " at " + std::to_string(rate) + " Hz";
            OFDMParams o = st->ofdm;
            FrameParams fr = st->frame;
            ModemConfig m = st->modem;
            std::vector<std::string> notes;
            validateParams(o, fr, m, "", notes);
            check(notes.empty(), what + ": the configuration checks change nothing" +
                                 (notes.empty() ? std::string() : ": " + notes.front()));
            decode(*st, carrierPlanOf(*st, 0), what);
        }
        check(lowest != 0, name + ": some device rate takes it");
    }
    std::printf("--- config_presets_test: %d passed, %d failed ---\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
