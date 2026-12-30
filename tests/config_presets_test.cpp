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
#include "link_rate.hpp"

#include <algorithm>
#include <cmath>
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

const char* wordOf(AirPreambles how) { return detail::preamblesToStr(how); }

constexpr AirPreambles kSettings[3] = {AirPreambles::Cadence, AirPreambles::Beacon, AirPreambles::None};

// The net rate every readout shows against what the transmitter puts on the
// air over its second superframe (the first starts with a preamble whatever is
// set): the packet room of its frames by the samples they take.
void shownAgainstSent(int slot, uint32_t device_rate, const std::string& name) {
    double shown[3] = {}, sent[3] = {};
    for (int i = 0; i < 3; ++i) {
        const auto st = std::make_unique<AppState>();
        st->applyPreset(slot);
        st->modem.sample_rate = device_rate;
        st->frame.preambles = kSettings[i];
        CarrierLinkConfig cfg;
        const LinkRate rate = carrierLinkRate(linkRateInputs(*st), 0, &cfg);
        check(rate.ok && cfg.air.preambles == kSettings[i], name + ": the rate follows the setting: " + rate.refusal);
        if (!rate.ok) return;
        shown[i] = rate.net_bps;
        CarrierTx tx(cfg);
        ComplexBuf out;
        for (int f = 0; f < 64; ++f) tx.emitFrame(out);
        uint64_t bytes = 0, samples = 0;
        for (int f = 0; f < 64; ++f) {
            bytes += tx.framePayloadBytes(0) + tx.framePayloadBytes(1);
            out.clear();
            samples += tx.emitFrame(out);
        }
        sent[i] = 8.0 * static_cast<double>(bytes) * cfg.ofdm.sample_rate / static_cast<double>(samples);
        check(std::abs(sent[i] - shown[i]) <= 0.005 * shown[i],
              name + ", " + wordOf(kSettings[i]) + ": shown " + std::to_string(shown[i]) +
                  " b/s, sent " + std::to_string(sent[i]));
    }
    std::printf("  %-22s shown/sent b/s: cadence %.0f/%.0f, beacon %.0f/%.0f, none %.0f/%.0f\n",
                name.c_str(), shown[0], sent[0], shown[1], sent[1], shown[2], sent[2]);
    check(shown[0] < shown[1] && shown[1] < shown[2], name + ": fewer preambles leave more for packets");
}

// Stereo set by hand on one layer: no preset takes it away, and a saved preset
// brings it back, for the streams that had it, also out of a file.
void stereoByHand() {
    const auto st = std::make_unique<AppState>();
    st->applyPreset(2);
    st->stream_configs[0].channels = 2;
    st->applyPreset(3);
    check(st->stream_configs[0].channels == 2 && st->stream_configs[1].channels == 1,
          "a preset of one layer leaves a stereo stream as it is");
    st->saveToPreset(kCustomPresetSlot);
    int layered = -1;
    for (int slot = 0; slot < static_cast<int>(NUM_PRESETS); ++slot)
        if (st->presets[static_cast<size_t>(slot)].valid && st->presets[static_cast<size_t>(slot)].frame.layered_mode) layered = slot;
    const auto back = std::make_unique<AppState>();
    std::vector<std::string> notes;
    std::string refusal;
    const bool loads = loadConfigDocument(serializeConfig(*st), *back, notes, refusal);
    check(loads, "the file loads: " + refusal);
    check(back->presets[static_cast<size_t>(kCustomPresetSlot)].stereo_streams == 1u, "a file keeps the preset's stereo streams");
    for (AppState* s : {st.get(), back.get()}) {
        s->applyPreset(layered);
        s->applyPreset(1);
        check(s->stream_configs[0].channels == 1, "after two layers and a mono preset: one channel");
        s->applyPreset(kCustomPresetSlot);
        check(s->stream_configs[0].channels == 2 && s->stream_configs[1].channels == 1,
              "the saved preset brings the stereo back, for its stream only");
    }
}

// What a file leaves out goes back to the default, the names and the streams
// turned off with it.
void namesNotInAFile() {
    const auto st = std::make_unique<AppState>();
    std::snprintf(st->station_name, sizeof st->station_name, "Yesterday");
    std::snprintf(st->stream_configs[0].name, sizeof st->stream_configs[0].name, "Old");
    st->rx_streams_off = 1u;
    std::vector<std::string> notes;
    std::string refusal;
    const bool loads = loadConfigDocument("{\"version\": 3}", *st, notes, refusal);
    check(loads, "an almost empty file loads: " + refusal);
    check(st->station_name[0] == '\0' && st->stream_configs[0].name[0] == '\0' && st->rx_streams_off == 0,
          "no name and no stream turned off is left of the session before");
}

// "preambles" in a file: written and read for both carriers, held by a custom
// preset, the default where the file has none, and refused when unknown.
void preamblesInAFile() {
    const auto st = std::make_unique<AppState>();
    st->applyPreset(1);
    for (const AirPreambles how : kSettings) {
        st->frame.preambles = how;
        st->saveToPreset(kCustomPresetSlot);
        const std::string doc = serializeConfig(*st);
        const auto back = std::make_unique<AppState>();
        back->frame.preambles = AirPreambles::None;
        std::vector<std::string> notes;
        std::string refusal;
        const bool ok = loadConfigDocument(doc, *back, notes, refusal);
        check(ok && back->frame.preambles == how, std::string("a file keeps \"") + wordOf(how) + "\": " + refusal);
        back->frame.preambles = AirPreambles::Cadence;
        back->applyPreset(kCustomPresetSlot);
        check(back->frame.preambles == how, std::string("a custom preset keeps \"") + wordOf(how) + "\"");
    }
    st->frame.preambles = AirPreambles::None;
    st->saveToPreset(kCustomPresetSlot);
    const std::string doc = serializeConfig(*st);
    // Every "preambles" of the document: its value replaced, or with "" the
    // member taken out (another one always follows it).
    const auto edited = [&](const std::string& to) {
        std::string d = doc;
        const std::string key = "\"preambles\"";
        for (size_t at = d.find(key); at != std::string::npos; at = d.find(key, at)) {
            if (to.empty()) {
                d.erase(at, d.find(',', at) + 1 - at);
                continue;
            }
            const size_t open = d.find('"', d.find(':', at));
            d.replace(open + 1, d.find('"', open + 1) - open - 1, to);
            at += key.size();
        }
        return d;
    };
    {
        const auto back = std::make_unique<AppState>();
        back->frame.preambles = AirPreambles::Cadence;
        std::vector<std::string> notes;
        std::string refusal;
        const bool ok = loadConfigDocument(edited(""), *back, notes, refusal);
        check(ok && back->frame.preambles == AirPreambles::Beacon, "a file without \"preambles\" gives the default: " + refusal);
    }
    {
        const auto back = std::make_unique<AppState>();
        std::vector<std::string> notes;
        std::string refusal;
        const bool ok = loadConfigDocument(edited("often"), *back, notes, refusal);
        std::string said = refusal;
        for (const std::string& n : notes) said += " | " + n;
        check(!ok && said.find("preambles: unknown value 'often'") != std::string::npos,
              "an unknown word is refused by name: " + said);
    }
}

} // namespace

int main() {
    std::printf("=== factory presets on a noiseless link ===\n");
    const auto base = std::make_unique<AppState>();
    int stereo = 0;
    for (const PresetConfig& p : base->presets) stereo += p.valid && p.frame.layered_mode != 0;
    check(stereo == 3, "three presets of stereo on two layers");
    {
        // Two channels for a preset of two layers, and one again after it.
        const auto st = std::make_unique<AppState>();
        for (int slot = 0; slot < static_cast<int>(NUM_PRESETS); ++slot) {
            const PresetConfig& p = base->presets[static_cast<size_t>(slot)];
            if (!p.valid || p.frame.layered_mode == 0) continue;
            st->applyPreset(slot);
            check(st->stream_configs[0].channels == 2, "a stereo preset gives the stream two channels");
            st->applyPreset(1);
            check(st->stream_configs[0].channels == 1, "a preset without stereo after it gives one");
        }
    }
    stereoByHand();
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
            if (first) shownAgainstSent(slot, rate, name);
        }
        check(lowest != 0, name + ": some device rate takes it");
    }
    preamblesInAFile();
    namesNotInAFile();
    std::printf("--- config_presets_test: %d passed, %d failed ---\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
