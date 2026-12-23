/**
 * @file gui_rate_test.cpp
 * @brief The net rate the window shows is that of the carrier on the air.
 *
 * For every factory preset and for combinations of FFT size, cyclic prefix,
 * width, and mode: the engine builds its links from the state (no device is
 * opened), and the Info panel, the link budget panel, and the preset dialog
 * must show carrierNetBitrate() of the configuration it built, or a dash where
 * it built none.
 */
#include "audio_engine.hpp"
#include "data_bridge.hpp"
#include "dialogs/preset_dialog.hpp"
#include "panels/info_panel.hpp"
#include "panels/link_budget_panel.hpp"
#include "link_rate.hpp"

#include <QApplication>
#include <QLabel>
#include <QTableWidget>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>

namespace gw {
/** Builds the engine's links from the state, on this thread, with no device. */
struct EngineLinkPeer {
    static void build(AudioEngine& e) {
        e.syncConfig();
        e.initDSP();
    }
    /** carrierNetBitrate() of the link carrier `i` got, or -1 when it got none. */
    static double netBitrate(AudioEngine& e, size_t i) {
        const auto& c = e.carriers_[i];
        return c.link ? carrierNetBitrate(c.link_cfg, c.link_cfg.tx_mode) : -1.0;
    }
};
} // namespace gw

using namespace gw;

namespace {

int g_fail = 0, g_cases = 0, g_refused = 0;
double g_worst_ms = 0.0;

void check(bool ok, const std::string& what) {
    if (ok) return;
    ++g_fail;
    std::printf("  [FAIL] %s\n", what.c_str());
}

QString rateText(double bps) {
    if (bps >= 1e6) return QString("%1 Mbps").arg(bps / 1e6, 0, 'f', 2);
    if (bps >= 1e3) return QString("%1 kbps").arg(bps / 1e3, 0, 'f', 1);
    return QString("%1 bps").arg(bps, 0, 'f', 0);
}

QString coarseText(double bps) {
    if (bps >= 1e6) return QString("%1 Mbps").arg(bps / 1e6, 0, 'f', 2);
    return QString("%1 kbps").arg(bps / 1e3, 0, 'f', 1);
}

/** One state: the engine against the rate function and the two panels. */
void runCase(const std::string& name, const std::function<void(AppState&)>& set,
             float papr = 0.f) {
    ++g_cases;
    AppState state;
    set(state);
    DataBridge bridge(state);
    AudioEngine engine(state, bridge);
    if (papr > 0.f) {
        AudioEngineConfig cfg = engine.engineConfig();
        cfg.papr.enabled = true;
        cfg.papr.reserve_fraction = papr;
        engine.setEngineConfig(cfg);
        state.papr_reserve_fraction = papr;
    }
    EngineLinkPeer::build(engine);
    const double built = EngineLinkPeer::netBitrate(engine, 0);

    const auto t0 = std::chrono::steady_clock::now();
    const LinkRate rate = carrierLinkRate(linkRateInputs(state), 0);
    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
    g_worst_ms = std::max(g_worst_ms, ms);

    InfoPanel info(state);
    info.refresh();
    LinkBudgetPanel budget(state);
    budget.recompute();
    const QString shown = info.findChild<QLabel*>("info_net_rate")->text();
    const QString shown_lb = budget.findChild<QLabel*>("lb_net_rate")->text();

    std::printf("  %-44s engine %12.1f  shown %-12s %6.2f ms%s%s\n", name.c_str(), built,
                shown.toUtf8().constData(), ms, rate.ok ? "" : "  refused: ",
                rate.refusal.substr(0, 60).c_str());

    if (built < 0.0) {
        ++g_refused;
        check(!rate.ok && !rate.refusal.empty(), name + ": a refused carrier has no rate");
        check(shown == "—", name + ": Info panel shows a dash, not " + shown.toStdString());
        check(shown_lb == "—", name + ": link budget shows a dash, not " + shown_lb.toStdString());
        check(!info.findChild<QLabel*>("info_net_rate")->toolTip().isEmpty(),
              name + ": the tooltip gives the reason");
        return;
    }
    check(rate.ok && std::fabs(rate.net_bps - built) <= 1e-9 * built,
          name + ": the rate function gives " + std::to_string(rate.net_bps) + " " + rate.refusal);
    check(shown == rateText(built), name + ": Info panel shows " + shown.toStdString());
    check(shown_lb == coarseText(built), name + ": link budget shows " + shown_lb.toStdString());
    const double parts[] = {rate.repeat_bps, rate.code_bps, rate.outer_bps,
                            rate.preamble_bps, rate.packet_bps};
    double sum = 0.0;
    for (const double p : parts) {
        check(p >= -1e-6 * rate.gross_bps, name + ": a part from gross to net is negative");
        sum += p;
    }
    check(std::fabs(rate.gross_bps - sum - rate.net_bps) <= 1e-6 * rate.gross_bps,
          name + ": the parts add up");
}

void presetDialogCase() {
    AppState state;
    PresetDialog dlg(state);
    QTableWidget* table = dlg.findChild<QTableWidget*>();
    for (int slot = 0; slot < static_cast<int>(NUM_PRESETS); ++slot) {
        if (!state.presets[static_cast<size_t>(slot)].valid) continue;
        AppState loaded;
        loaded.applyPreset(slot);
        DataBridge bridge(loaded);
        AudioEngine engine(loaded, bridge);
        EngineLinkPeer::build(engine);
        const double built = EngineLinkPeer::netBitrate(engine, 0);
        const QString shown = table->item(slot, 4)->text();
        check(shown == (built < 0.0 ? QString("—") : coarseText(built)),
              "preset dialog row " + std::to_string(slot) + " shows " + shown.toStdString());
    }
}

} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);

    AppState probe;
    for (int slot = 0; slot < static_cast<int>(NUM_PRESETS); ++slot) {
        if (!probe.presets[static_cast<size_t>(slot)].valid) continue;
        runCase("preset " + std::to_string(slot) + " " +
                    probe.presets[static_cast<size_t>(slot)].getName(),
                [slot](AppState& s) { s.applyPreset(slot); });
    }
    presetDialogCase();

    struct Mode { Modulation m; FECRate r; const char* name; };
    const Mode modes[] = {{Modulation::BPSK, FECRate::Rate_1_4, "BPSK 1/4"},
                          {Modulation::QPSK, FECRate::Rate_1_2, "QPSK 1/2"},
                          {Modulation::QAM64, FECRate::Rate_3_4, "64-QAM 3/4"},
                          {Modulation::QAM1024, FECRate::Rate_8_9, "1024-QAM 8/9"}};
    for (const uint16_t fft : {64, 256, 1024})
        for (const CyclicPrefix cp : {CyclicPrefix::CP_1_4, CyclicPrefix::CP_1_16})
            for (const float bw : {0.f, 9000.f})
                for (const Mode& m : modes)
                    runCase("FFT " + std::to_string(fft) +
                                (cp == CyclicPrefix::CP_1_4 ? " CP 1/4 " : " CP 1/16 ") +
                                (bw == 0.f ? "auto " : "9 kHz ") + m.name,
                            [&](AppState& s) {
                                s.ofdm.fft_size = fft;
                                s.ofdm.cyclic_prefix = cp;
                                s.ofdm.modulation = m.m;
                                s.frame.fec_rate = m.r;
                                s.modem.signal_bw = bw;
                                s.ofdm.target_bw_hz = bw;
                            });

    // Refusals and the settings that change the link.
    runCase("no such mode", [](AppState& s) {
        s.ofdm.modulation = Modulation::QAM4096;
        s.frame.fec_rate = FECRate::Rate_1_4;
    });
    runCase("band below 0 Hz", [](AppState& s) { s.modem.center_freq = 500.f; });
    runCase("preamble pinned too short", [](AppState& s) {
        s.applyPreset(0);
        s.frame.profile_long_syms = 2;
    });
    runCase("preamble pinned long", [](AppState& s) { s.frame.profile_long_syms = 16; });
    runCase("OFDM rate above the device rate", [](AppState& s) { s.ofdm.sample_rate = 96000; });
    runCase("peak reduction", [](AppState&) {}, 0.05f);
    runCase("two carriers, no stream on carrier 2", [](AppState& s) {
        s.carrier2.enabled = true;
        s.carrier2.ofdm = s.ofdm;
    });
    runCase("two carriers", [](AppState& s) {
        s.modem.sample_rate = 96000;
        s.ofdm.fft_size = 256;
        s.modem.signal_bw = 7000.f;
        s.carrier2.enabled = true;
        s.carrier2.ofdm = s.ofdm;
        s.carrier2.ofdm.target_bw_hz = 7000.f;
        s.carrier2.center_hz = 30000.0;
        s.stream_configs[1].enabled = true;
        s.carrier2.stream_mask = 2;
    });
    runCase("two carriers that overlap", [](AppState& s) {
        s.carrier2.enabled = true;
        s.carrier2.ofdm = s.ofdm;
        s.carrier2.center_hz = static_cast<double>(s.modem.center_freq);
        s.stream_configs[1].enabled = true;
        s.carrier2.stream_mask = 2;
    });

    std::printf("\n%d states, %d refused, slowest rate call %.2f ms\n", g_cases, g_refused, g_worst_ms);
    std::printf("%s (%d failures)\n", g_fail == 0 ? "ALL PASS" : "FAILURES", g_fail);
    return g_fail == 0 ? 0 : 1;
}
