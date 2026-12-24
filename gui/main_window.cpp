/**
 * @file main_window.cpp
 */
#include "main_window.hpp"
#include "rx_status.hpp"

#include "widgets/spectrum_widget.hpp"
#include "widgets/constellation_widget.hpp"
#include "widgets/meter_widget.hpp"
#include "panels/tx_panel.hpp"
#include "panels/rx_panel.hpp"
#include "panels/alarm_panel.hpp"
#include "panels/info_panel.hpp"
#include "panels/stream_panel.hpp"
#include "panels/link_budget_panel.hpp"
#include "panels/tuning_panel.hpp"
#include "panels/param_edit.hpp"
#include "widgets/scope_widget.hpp"
#include "widgets/channel_response_widget.hpp"
#include "widgets/eye_diagram_widget.hpp"
#include "widgets/pls_status_widget.hpp"
#include "dialogs/preset_dialog.hpp"
#include "dialogs/alarm_config_dialog.hpp"
#include "dialogs/device_dialog.hpp"
#include "dialogs/hierarchical_dialog.hpp"
#include "dialogs/help_dialog.hpp"
#include "../include/config_json.hpp"

#include <QMenuBar>
#include <QStatusBar>
#include <QSplitter>
#include <QScrollArea>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QWidget>
#include <QCloseEvent>
#include <QMessageBox>
#include <QStringList>
#include <QSettings>
#include <QByteArray>
#include <QApplication>
#include <QFileDialog>
#include <QShortcut>
#include <QKeySequence>
#include <QPixmap>
#include <QPushButton>
#include <QActionGroup>
#include <QToolBar>
#include <QStyle>
#include <QTimer>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QStandardPaths>
#include <QHBoxLayout>

namespace gw {

namespace {

// Every UI preference lives in group "MainWindow" of the application's
// settings store: the platform default format (the registry on Windows,
// HKCU\Software\<organization>\MainWindow) under the organization the
// QApplication was given (main.cpp: "Groundwave"). Taking both from the
// application instead of hard-coding them is what lets a harness — the
// gui_walker toggles every checkable action — point the whole store
// somewhere else (QSettings::setDefaultFormat/setPath) instead of
// rewriting the operator's real preferences.
class UiSettings : public QSettings {
public:
    UiSettings()
        : QSettings(QSettings::defaultFormat(), QSettings::UserScope,
                    QCoreApplication::organizationName().isEmpty()
                        ? QStringLiteral("Groundwave")
                        : QCoreApplication::organizationName(),
                    QStringLiteral("MainWindow")) {}
};

} // namespace

MainWindow::MainWindow(AppState& state, QWidget* parent)
    : QMainWindow(parent)
    , state_(state)
    , bridge_(state, this)
    , engine_(state, bridge_)
{
    setWindowTitle(QStringLiteral("Groundwave  v%1.%2  ·  beta")
        .arg(GW_VERSION_MAJOR).arg(GW_VERSION_MINOR));
    // Minimum sized to fit a 1366×768 laptop at 100% scale (with room for
    // the taskbar) — heavy panels grow scroll bars below their natural
    // width instead of forcing a giant window. Default opens comfortably
    // larger on big displays.
    setMinimumSize(1024, 680);
    resize(1680, 980);

    buildLayout();
    buildMenuBar();
    buildStatusBar();
    buildKeyboardShortcuts();

    // ---- Toolbar: one-click access to the actions people hunt the menus
    // for. Deliberately stateless triggers only (start/stop/save/load/
    // export/help) — the stateful TX toggle stays on the TX panel, which
    // owns that logic. ----
    {
        auto* tb = addToolBar("Main");
        tb->setObjectName("mainToolbar");   // restoreState() needs a name
        tb->setMovable(false);
        tb->setIconSize(QSize(16, 16));
        auto std_icon = [this](QStyle::StandardPixmap sp) {
            return this->style()->standardIcon(sp);
        };
        auto* a_start = tb->addAction(
            std_icon(QStyle::SP_MediaPlay), "Start engine",
            [this]() { engine_.startup(); });
        a_start->setToolTip("Start the modem engine (F9)");
        auto* a_stop = tb->addAction(
            std_icon(QStyle::SP_MediaStop), "Stop engine",
            [this]() { engine_.shutdown(); });
        a_stop->setToolTip("Stop the modem engine (F10)");
        tb->addSeparator();
        auto* a_save = tb->addAction(
            std_icon(QStyle::SP_DialogSaveButton), "Save config",
            [this]() { saveConfigInteractive(); });
        a_save->setToolTip("Save configuration to JSON (Ctrl+S)");
        auto* a_load = tb->addAction(
            std_icon(QStyle::SP_DialogOpenButton), "Load config",
            [this]() { loadConfigInteractive(); });
        a_load->setToolTip("Load configuration from JSON (Ctrl+O)");
        tb->addSeparator();
        auto* a_png = tb->addAction(
            std_icon(QStyle::SP_FileDialogContentsView), "Export spectrum",
            [this]() { exportSpectrumPNG(); });
        a_png->setToolTip("Export spectrum + waterfall as PNG (Ctrl+E)");
        auto* a_help = tb->addAction(
            std_icon(QStyle::SP_DialogHelpButton), "Help",
            [this]() {
                // Same modeless pattern as the Help menu.
                auto* h = new HelpDialog(this);
                h->setAttribute(Qt::WA_DeleteOnClose);
                h->showTab(0);
                h->show();
            });
        a_help->setToolTip("Open the operator guide (F1)");
        tb->addSeparator();
        // The Operate-mode toggle is the View-menu QAction itself (added
        // there by buildMenuBar, which runs before this block) — one
        // action, two surfaces, always in sync.
        if (auto* op = menuBar()->findChild<QAction*>("act_operate")) {
            tb->addAction(op);
        }
    }

    // ---- Wire DataBridge signals to widgets ----
    connect(&bridge_, &DataBridge::spectrumReady,
            spectrum_widget_, &SpectrumWidget::onSpectrumReady);

    // Drag-to-tune: the spectrum band overlay edits Fc/BW in AppState
    // live during the drag; on release it fires ONE engine rebuild and
    // refreshes every panel that displays those fields.
    connect(spectrum_widget_, &SpectrumWidget::tuneChanged, [this]() {
        float fc, bw;
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            fc = state_.modem.center_freq;
            bw = state_.modem.signal_bw;
        }
        if (tx_panel_)          tx_panel_->refreshFromState();
        if (info_panel_)        info_panel_->refresh();
        if (link_budget_panel_) link_budget_panel_->recompute();
        engine_.onConfigChanged();
        statusBar()->showMessage(
            QString("Tuned: Fc %1 kHz, BW %2 kHz")
                .arg(fc / 1000.f, 0, 'f', 2)
                .arg(bw / 1000.f, 0, 'f', 2), 3000);
    });
    connect(spectrum_widget_, &SpectrumWidget::tuneRefused, this,
            [this](const QString& why) {
        statusBar()->showMessage("Tuning not changed: " + why, 8000);
    });
    connect(&bridge_, &DataBridge::constellationReady,
            constellation_widget_, &ConstellationWidget::onConstellationReady);
    connect(&bridge_, &DataBridge::metersUpdated,
            meter_widget_, &MeterWidget::onMetersUpdated);
    connect(&bridge_, &DataBridge::statsUpdated,
            rx_panel_, &RxPanel::onStatsUpdated);
    connect(&bridge_, &DataBridge::agcUpdated,
            rx_panel_, &RxPanel::onAgcUpdated);
    connect(&bridge_, &DataBridge::alarmsUpdated,
            alarm_panel_, &AlarmPanel::onAlarmsUpdated);
    connect(&bridge_, &DataBridge::statsUpdated,
            [this](gw::ModemStats s) {
        // Status bar: the receive status line and the SNR, a dash without one.
        status_snr_->setText(std::isfinite(s.snr_db)
            ? QString("SNR  %1 dB").arg(s.snr_db, 0, 'f', 1)
            : QStringLiteral("SNR  —"));
        const bool good = (s.rx_status == RxStatus::Receiving);
        const bool bad  = (s.rx_status == RxStatus::TooWeak);
        status_sync_->setText(QString(good ? "● %1" : (bad ? "✗ %1" : "○ %1"))
                                  .arg(QString::fromStdString(rxStatusText(s))));
        status_sync_->setStyleSheet(
            QString("color:%1;font-size:11px;")
                .arg((good ? style::textOk()
                           : bad ? style::textError()
                                 : style::textWarn()).name()));

        // Engine tick latency. Color thresholds:
        //   < 10 ms  green  (engine is comfortable)
        //   < 50 ms  amber  (bursty — UI may feel choppy)
        //   ≥ 50 ms  red    (engine is over budget — hang likely)
        QColor tcol = (s.tick_max_ms < 10.f)
                        ? style::textFaint()
                        : (s.tick_max_ms < 50.f)
                            ? style::textWarn()
                            : style::textError();
        status_tick_->setText(
            QString("eng max %1ms / avg %2ms")
                .arg(s.tick_max_ms, 0, 'f', 1)
                .arg(s.tick_avg_ms, 0, 'f', 1));
        status_tick_->setStyleSheet(QString("color:%1;font-size:11px;"
            "font-family:'SF Mono',Menlo,'DejaVu Sans Mono',monospace;")
            .arg(tcol.name()));

        // Engine state + frame counters. The user reported "TX button
        // does nothing" — visibly tracking frames_tx/frames_rx makes
        // that diagnosable. Color goes green once frames are flowing,
        // amber if engine is up but idle, red if engine is offline.
        bool engine_alive = engine_.isRunning();
        QColor ecol;
        QString ename;
        if (!engine_alive) {
            ecol  = style::textError();
            ename = "OFFLINE";
        } else if (s.frames_tx > 0 || s.frames_rx > 0) {
            ecol  = style::textOk();
            ename = "RUNNING";
        } else {
            ecol  = style::textWarn();
            ename = "IDLE";
        }
        status_engine_->setText(
            QString("ENGINE %1  ·  TX %2  RX %3")
                .arg(ename).arg(s.frames_tx).arg(s.frames_rx));
        status_engine_->setStyleSheet(QString("color:%1;font-size:11px;"
            "font-family:'SF Mono',Menlo,'DejaVu Sans Mono',monospace;")
            .arg(ecol.name()));

        // Audio-monitor health as the engine reports it (EngineStatus::
        // monitor_state: 0 not started, 1 running, 2 failed). Restyled only
        // when it changes.
        int monitor_state = 0;
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            monitor_state = state_.engine_status.monitor_state;
        }
        if (monitor_state != audio_monitor_state_)
            setAudioMonitorIndicator(monitor_state);
    });
    // Every path that applies, saves or renames a preset ends here, either
    // by calling refreshPresetLabel() directly or by emitting this signal.
    // (The signal used to have no emitter and no other subscriber, so New
    // Config and PresetDialog's save/rename left the label stale.)
    connect(&bridge_, &DataBridge::presetsChanged,
            this, &MainWindow::refreshPresetLabel);

    // An edit the validator refused, or one that moved a dependent value:
    // say so next to the control the user just used (the status bar).
    connect(tx_panel_, &TxPanel::editRejected, this,
            [this](const QString& why) { statusBar()->showMessage(why, 8000); });
    connect(tx_panel_, &TxPanel::editNote, this,
            [this](const QString& note) { statusBar()->showMessage(note, 6000); });

    // Refresh info panel when config changes
    connect(tx_panel_, &TxPanel::configChanged,
            info_panel_, &InfoPanel::refresh);

    // Real-time link-budget recompute on any TX config change
    connect(tx_panel_, &TxPanel::configChanged,
            link_budget_panel_, &LinkBudgetPanel::recompute);

    // ---- Wire TxPanel config changes to AudioEngine ----
    connect(tx_panel_, &TxPanel::configChanged,
            &engine_, &AudioEngine::onConfigChanged);

    // uiOnlyChange: emitted by the TX button (and other state changes
    // that don't need a DSP rebuild). Refresh dependent UI but DO NOT
    // call engine.onConfigChanged() — that would teardown/rebuild the
    // DSP chain and briefly null out the encoders, causing processTX
    // to skip with the early-null guard. The engine reads tx_enabled
    // fresh from AppState every tick so the change takes effect on the
    // next tick automatically (~10 ms latency).
    connect(tx_panel_, &TxPanel::uiOnlyChange,
            info_panel_, &InfoPanel::refresh);
    connect(tx_panel_, &TxPanel::uiOnlyChange,
            link_budget_panel_, &LinkBudgetPanel::recompute);
    connect(tx_panel_, &TxPanel::uiOnlyChange, this, [this]() { announceTx(); });
    // What the engine does with a keyed transmitter is watched, so the button
    // and the status bar follow a stopped engine or a refused configuration.
    {
        auto* watch = new QTimer(this);
        connect(watch, &QTimer::timeout, this, [this]() { watchTx(); });
        watch->start(250);
    }

    // Inline Hier button on TX panel opens the same dialog the Engine
    // menu does — keeps the configuration single-sourced.
    connect(tx_panel_, &TxPanel::hierarchicalRequested,
            this, &MainWindow::openHierarchicalDialog);

    // ---- Wire AudioEngine status ----
    // engineError carries errors AND notices (device fallback, a refused
    // decoder or hierarchical split, IQ playback end). The status bar shows
    // it transiently; the Info panel keeps the last one (EngineStatus).
    connect(&engine_, &AudioEngine::engineError, this, [this](const QString& msg) {
        statusBar()->showMessage("Engine: " + msg, 8000);
        // A notice can mean the engine rewrote AppState while building the
        // DSP: it sets the base modulation to match a hierarchical split,
        // or writes the split back as disabled when it refuses it. Re-read
        // so the TX panel and link budget show what is running.
        if (tx_panel_)          tx_panel_->refreshFromState();
        // The same notice carries the engine's write of the resolved device
        // rate (the Automatic entry names it).
        refreshAutomaticRateLabel();
        if (link_budget_panel_) link_budget_panel_->recompute();
        refreshEvmDetailAction();
    });

    // ---- Wire stream panel + scope ----
    connect(stream_panel_, &StreamPanel::streamConfigChanged,
            &engine_, &AudioEngine::onConfigChanged);
    connect(stream_panel_, &StreamPanel::notice, this,
            [this](const QString& why) { statusBar()->showMessage(why, 10000); });
    // A carrier left without a stream cannot run, so its rate depends on them.
    connect(stream_panel_, &StreamPanel::streamConfigChanged,
            info_panel_, &InfoPanel::refresh);
    connect(stream_panel_, &StreamPanel::streamConfigChanged,
            link_budget_panel_, &LinkBudgetPanel::recompute);
    connect(&bridge_, &DataBridge::streamLevels,
            stream_panel_, &StreamPanel::onStreamLevels);
    connect(&bridge_, &DataBridge::scopeSamples,
            scope_widget_, [this](const std::vector<float>& s) {
                scope_widget_->pushSamples(s.data(), s.size());
            });

    // ---- Diagnostics widgets ----
    connect(&bridge_, &DataBridge::channelResponseReady,
            channel_widget_,
            [this](const std::vector<float>& mag_db) {
                channel_widget_->pushEstimate(mag_db);
            });
    connect(&bridge_, &DataBridge::eyeSamplesReady,
            eye_widget_,
            [this](const std::vector<float>& s, int sps) {
                eye_widget_->pushSamples(s.data(), s.size(), sps);
            });
    connect(&bridge_, &DataBridge::plsUpdated,
            pls_widget_,
            [this](int mod, int fec, int slot, int total, bool ok, int conf) {
                pls_widget_->update(static_cast<Modulation>(mod),
                                    static_cast<FECRate>(fec),
                                    slot, total, ok, conf);
            });

    // Engine report: the Info panel's hierarchical/engine blocks and the
    // per-stream protection column follow the running engine every tick.
    connect(&bridge_, &DataBridge::statsUpdated,
            info_panel_, [this](gw::ModemStats) { info_panel_->refreshLive(); });
    connect(&bridge_, &DataBridge::statsUpdated,
            stream_panel_, [this](gw::ModemStats) {
                stream_panel_->refreshProtection();
            });

    // ---- Tuning panel ----
    connect(tuning_panel_, &TuningPanel::configChanged,
            &engine_, &AudioEngine::onConfigChanged);
    connect(&bridge_, &DataBridge::statsUpdated,
            tuning_panel_, &TuningPanel::onStatsUpdated);

    // ---- Squelch + PAPR readout on the meter widget ----
    connect(&bridge_, &DataBridge::statsUpdated,
            this, [this](gw::ModemStats s) {
                meter_widget_->setTxPapr(s.papr_tx_db);
                std::lock_guard<std::mutex> lock(state_.mtx);
                // The squelch acts after the RX gain, the meter reads ahead of it.
                meter_widget_->setSquelchThreshold(
                    state_.modem.squelch.open_threshold_db - state_.modem.rx_gain_db);
            });

    // Snapshot the pristine arrangement BEFORE any saved state is applied —
    // this is what View -> Reset Layout restores to.
    default_dock_state_ = saveState();

    // Restore layout
    UiSettings settings;
    if (settings.contains("geometry"))
        restoreGeometry(settings.value("geometry").toByteArray());
    if (settings.contains("windowState"))
        restoreState(settings.value("windowState").toByteArray());

    // Restore persisted UI preferences (engine toggles + view options)
    // BEFORE the engine starts, so the restored engine config is what the
    // first initDSP sees.
    restoreUiPrefs();

    // Session state (AppState as of the last exit), also before the engine
    // starts so the first initDSP sees it.
    loadSessionAtStart();

    bridge_.start(33);   // ~30 fps

    // Start audio engine
    engine_.startup();

    // First-run welcome card (once; re-openable via Help → Welcome Tour…).
    // Deferred so it pops over the shown window, not before it.
    {
        UiSettings s;
        if (!s.value("tour/shown", false).toBool()) {
            s.setValue("tour/shown", true);
            QTimer::singleShot(500, this, [this]() { showWelcomeTour(); });
        }
    }
}

// =========================================================================
// UI preference persistence
// =========================================================================

namespace {
// Version of the persisted UI preferences. saveUiPrefs() writes every
// toggle on exit whether or not the user ever touched it, so a stored value
// cannot be told apart from the default of the build that wrote it. Bump
// this when a default or a unit changes, and skip the affected keys when
// reading an older set:
//   2 - ORBGRAND default ON -> OFF, MMSE default OFF -> ON (decoder and
//       channel-estimation defaults now follow AudioEngineConfig), and the
//       spectrum analyzer calibrated to 0 dBFS full scale (traces moved up
//       about 12 dB), which invalidates a stored manual dB range.
constexpr int kUiPrefsVersion = 2;
} // namespace

void MainWindow::restoreUiPrefs() {
    UiSettings s;
    const int prefs_version = s.value("prefs/version", 1).toInt();
    const bool pre_v2 = (prefs_version < 2);
    // Checkable menu actions: restoring via setChecked() fires the same
    // toggled handler the user would, so engine config and widgets follow.
    const struct { const char* name; const char* key; } toggles[] = {
        {"act_orbgrand", "engine/orbgrand"},
        {"act_awgn20",   "engine/awgn20"},
        {"act_mmse",     "engine/mmse"},
        {"act_dd",       "engine/dd"},
        {"act_bicm",     "engine/bicm"},
        {"act_papr",     "engine/papr"},
        {"act_mask",     "view/mask"},
        {"act_evm",      "view/evm"},
        {"act_theme",    "view/theme"},
        {"act_peakhold", "view/peakhold"},
        {"act_avg",      "view/avg"},
        {"act_autorange","view/autorange"},
        {"act_operate",  "view/operate"},
    };
    for (const auto& t : toggles) {
        if (!s.contains(t.key)) continue;
        // Written by a build whose default differed: keep the new default.
        if (pre_v2 && (qstrcmp(t.key, "engine/orbgrand") == 0 ||
                       qstrcmp(t.key, "engine/mmse") == 0)) continue;
        if (auto* a = menuBar()->findChild<QAction*>(t.name)) {
            a->setChecked(s.value(t.key).toBool());
        }
    }

    // Audio devices, persisted by name and backend id (indices shift across
    // reboots and hot-plug). Resolve against a fresh enumeration — the id
    // first, then a name no other device shares; if a saved device is gone
    // or cannot be told apart, stay in loopback rather than TX-ing into
    // whatever device inherited the index. The engine receives the identity
    // too, since it opens the devices from an enumeration of its own.
    if (s.value("audio/hw_on", false).toBool()) {
        const QString want_pb  = s.value("audio/pb_name").toString();
        const QString want_cap = s.value("audio/cap_name").toString();
        const QByteArray id_pb  = s.value("audio/pb_id").toByteArray();
        const QByteArray id_cap = s.value("audio/cap_id").toByteArray();
        HWAudioDevice probe;
        if (probe.init()) {
            auto resolve = [](const std::vector<AudioDeviceInfo>& devs,
                              const QString& name, const QByteArray& id) {
                if (name.isEmpty() && id.isEmpty()) return -1;   // system default
                std::vector<uint8_t> raw;
                raw.reserve(static_cast<size_t>(id.size()));
                for (char c : id) raw.push_back(static_cast<uint8_t>(c));
                if (!raw.empty()) {
                    for (size_t i = 0; i < devs.size(); ++i)
                        if (devs[i].raw_id == raw) return static_cast<int>(i);
                }
                int match = -2, count = 0;
                for (size_t i = 0; i < devs.size(); ++i) {
                    if (!name.isEmpty() &&
                        QString::fromStdString(devs[i].name) == name) {
                        if (count++ == 0) match = static_cast<int>(i);
                    }
                }
                return (count == 1) ? match : -2;   // missing or ambiguous
            };
            const auto& pbs  = probe.playbackDevices();
            const auto& caps = probe.captureDevices();
            const int pb  = resolve(pbs,  want_pb,  id_pb);
            const int cap = resolve(caps, want_cap, id_cap);
            if (pb != -2 && cap != -2) {
                auto cfg = engine_.engineConfig();
                cfg.use_hw_audio    = true;
                cfg.playback_device = pb;
                cfg.capture_device  = cap;
                cfg.playback_device_id = (pb >= 0) ? pbs[static_cast<size_t>(pb)].raw_id
                                                   : std::vector<uint8_t>();
                cfg.playback_device_name = (pb >= 0) ? pbs[static_cast<size_t>(pb)].name
                                                     : std::string();
                cfg.capture_device_id = (cap >= 0) ? caps[static_cast<size_t>(cap)].raw_id
                                                   : std::vector<uint8_t>();
                cfg.capture_device_name = (cap >= 0) ? caps[static_cast<size_t>(cap)].name
                                                     : std::string();
                engine_.setEngineConfig(cfg);
                refreshDeviceRates();
            } else {
                statusBar()->showMessage(
                    "Saved audio device not found — starting in loopback",
                    5000);
            }
        }
    }
    if (auto* g = menuBar()->findChild<QActionGroup*>("grp_colormap")) {
        int cm = s.value("view/colormap", 0).toInt();
        for (QAction* a : g->actions()) {
            if (a->data().toInt() == cm) { a->setChecked(true); break; }
        }
        spectrum_widget_->setColormap(cm);
    }
    // Manual dB range only matters when auto-range is off. A range saved
    // before the analyzer calibration refers to a scale ~12 dB lower.
    if (!pre_v2 && !s.value("view/autorange", true).toBool() &&
        s.contains("view/dbmin") && s.contains("view/dbmax")) {
        spectrum_widget_->setDbRange(s.value("view/dbmin").toFloat(),
                                     s.value("view/dbmax").toFloat());
    }
}

void MainWindow::saveUiPrefs() {
    UiSettings s;
    const struct { const char* name; const char* key; } toggles[] = {
        {"act_orbgrand", "engine/orbgrand"},
        {"act_awgn20",   "engine/awgn20"},
        {"act_mmse",     "engine/mmse"},
        {"act_dd",       "engine/dd"},
        {"act_bicm",     "engine/bicm"},
        {"act_papr",     "engine/papr"},
        {"act_mask",     "view/mask"},
        {"act_evm",      "view/evm"},
        {"act_theme",    "view/theme"},
        {"act_peakhold", "view/peakhold"},
        {"act_avg",      "view/avg"},
        {"act_autorange","view/autorange"},
        {"act_operate",  "view/operate"},
    };
    for (const auto& t : toggles) {
        if (auto* a = menuBar()->findChild<QAction*>(t.name)) {
            s.setValue(t.key, a->isChecked());
        }
    }
    s.setValue("prefs/version", kUiPrefsVersion);
    s.setValue("view/colormap", spectrum_widget_->colormap());
    s.setValue("view/dbmin", spectrum_widget_->minDb());
    s.setValue("view/dbmax", spectrum_widget_->maxDb());
    // (audio/* keys are written at Device-palette apply time.)
}

// =========================================================================
// Theme, preset label, status-bar restyle, EVM-detail availability
// =========================================================================

void MainWindow::applyTheme(bool light) {
    auto* app = qobject_cast<QApplication*>(QCoreApplication::instance());
    if (!app) return;
    // The runtime token first: the custom-painted instruments read it from
    // paintEvent, and the update() calls below must see the new value.
    style::setTheme(light ? style::Theme::Light : style::Theme::Dark);
    app->setStyleSheet(light
        ? style::buildStyleSheet() + style::buildLightStyleSheet()
        : style::buildStyleSheet());
    restyleStatusBar();
    // A stylesheet change repolishes the widgets Qt paints, but the nine
    // widgets that draw their own faces (spectrum, waterfall, constellation,
    // eye, channel response, scope, meters, PLS, hier flow) only re-read the
    // theme when they repaint.
    const auto widgets = app->allWidgets();
    for (QWidget* w : widgets) w->update();
}

void MainWindow::refreshPresetLabel() {
    // active_preset_slot and presets[] are mutated under state_.mtx by
    // applyPreset/saveToPreset, so snapshot before touching the widget.
    QString name;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        const int slot = state_.active_preset_slot;
        if (slot >= 0 && slot < static_cast<int>(NUM_PRESETS))
            name = QString::fromUtf8(
                state_.presets[static_cast<size_t>(slot)].name);
    }
    status_preset_->setText(name.isEmpty() ? QStringLiteral("Custom") : name);
}

void MainWindow::restyleStatusBar() {
    const QString mono =
        QStringLiteral("font-family:'SF Mono',Menlo,'DejaVu Sans Mono',monospace;");
    const QString dim   = QString("color:%1;font-size:11px;")
                              .arg(style::textDim().name());
    const QString faint = QString("color:%1;font-size:11px;")
                              .arg(style::textFaint().name());
    if (status_snr_)    status_snr_->setStyleSheet(dim + mono);
    if (status_preset_) status_preset_->setStyleSheet(faint);
    if (status_tick_)   status_tick_->setStyleSheet(faint + mono);
    // status_sync_ / status_engine_ carry a state colour and are rewritten
    // on the next stats tick (33 ms), so they need no restyle here.
    setAudioMonitorIndicator(audio_monitor_state_);
}

void MainWindow::setAudioMonitorIndicator(int state) {
    audio_monitor_state_ = state;
    if (!status_audio_) return;
    switch (state) {
        case 1:
            status_audio_->setText(QStringLiteral("\u25CF AUDIO"));
            status_audio_->setStyleSheet(
                QString("color:%1;font-size:11px;").arg(style::textOk().name()));
            status_audio_->setToolTip(
                "Audio monitor is running: decoded audio is being played to "
                "the selected output device.");
            status_audio_->setVisible(true);
            break;
        case 2:
            status_audio_->setText(QStringLiteral("\u2717 AUDIO"));
            status_audio_->setStyleSheet(
                QString("color:%1;font-size:11px;").arg(style::textError().name()));
            status_audio_->setToolTip(
                "Audio monitor failed to start \u2014 no decoded audio is being "
                "played. Pick a different device in Engine \u2192 Audio Devices\u2026");
            status_audio_->setVisible(true);
            break;
        default:
            // Not started (engine stopped, or no monitor requested): nothing
            // to assert either way, so the label stays hidden. Monitor
            // failures also reach the user through the engine's notices.
            status_audio_->clear();
            status_audio_->setVisible(false);
            break;
    }
}

void MainWindow::refreshEvmDetailAction() {
    auto* act = menuBar()->findChild<QAction*>("act_evm");
    if (!act) return;
    Modulation mod;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        mod = state_.ofdm.modulation;
    }
    // The classification is a nearest-reference search per received point:
    // O(points x constellation size). ConstellationWidget caps it at 64
    // reference points, above which the mode draws the plain scatter.
    const bool affordable = (bitsPerSymbol(mod) <= 6);
    act->setEnabled(affordable);
    act->setToolTip(affordable
        ? QStringLiteral(
              "Colour each received symbol by its distance to the nearest "
              "reference point: red past 15 % of the symbol spacing, faint "
              "grey inside it. Left-clicking the constellation toggles the "
              "same mode.")
        : QString("Unavailable on %1: the per-symbol nearest-reference "
                  "search is capped at 64 constellation points (64-QAM). "
                  "Select a lower-order modulation to use it.")
              .arg(QString::fromUtf8(modulationName(mod))));
}

// =========================================================================
// Layout
// =========================================================================

void MainWindow::buildLayout() {
    setDockOptions(QMainWindow::AnimatedDocks |
                   QMainWindow::AllowNestedDocks |
                   QMainWindow::AllowTabbedDocks);

    // ---- Central widget: spectrum (top) + constellation (bottom) ----
    spectrum_widget_     = new SpectrumWidget(state_);
    constellation_widget_ = new ConstellationWidget(state_);
    meter_widget_        = new MeterWidget;

    // Minimum sizes ensure widgets don't get squeezed below readability when
    // docks are dragged in.
    spectrum_widget_->setMinimumHeight(160);
    constellation_widget_->setMinimumSize(280, 280);  // square-ish
    meter_widget_->setMinimumWidth(140);

    // Vertical splitter: spectrum on top, const+meter on bottom.
    // Roughly 1:1 vertical (was 3:2) so the constellation has real estate.
    auto* central_split = new QSplitter(Qt::Vertical);
    central_split->setHandleWidth(1);
    central_split->setStyleSheet(
        "QSplitter::handle { background:#1C1C24; }"
        "QSplitter::handle:hover { background:#0099FF60; }");
    central_split->addWidget(spectrum_widget_);

    // Bottom row: constellation (large) | meter (narrow)
    auto* bottom_w = new QWidget;
    auto* bottom_h = new QHBoxLayout(bottom_w);
    bottom_h->setContentsMargins(0, 0, 0, 0);
    bottom_h->setSpacing(0);
    auto* bottom_split = new QSplitter(Qt::Horizontal);
    bottom_split->setHandleWidth(1);
    bottom_split->setStyleSheet(
        "QSplitter::handle { background:#1C1C24; }"
        "QSplitter::handle:hover { background:#0099FF60; }");
    bottom_split->addWidget(constellation_widget_);
    bottom_split->addWidget(meter_widget_);
    bottom_split->setStretchFactor(0, 5);  // was 3 — give constellation more
    bottom_split->setStretchFactor(1, 1);
    bottom_h->addWidget(bottom_split);
    central_split->addWidget(bottom_w);
    // Spectrum and bottom row roughly equal — was 3:2 (constellation cramped)
    central_split->setStretchFactor(0, 1);
    central_split->setStretchFactor(1, 1);

    setCentralWidget(central_split);

    // ---- Panels ----
    tx_panel_    = new TxPanel(state_);
    rx_panel_    = new RxPanel(state_);
    alarm_panel_ = new AlarmPanel(state_);
    info_panel_  = new InfoPanel(state_);
    stream_panel_ = new StreamPanel(state_);
    stream_panel_->setEngine(&engine_);
    scope_widget_ = new ScopeWidget();
    link_budget_panel_ = new LinkBudgetPanel(state_);
    tuning_panel_      = new TuningPanel(state_);
    channel_widget_    = new ChannelResponseWidget(state_);
    eye_widget_        = new EyeDiagramWidget();
    pls_widget_        = new PLSStatusWidget();

    // Helper that wraps a panel in a vertical scroll area so docks always
    // honor the available height — content scrolls when window is too short
    // or when other docks consume vertical space. Horizontal scrolling is
    // disabled so panels reflow cleanly when the dock is resized.
    auto makeScrollable = [](QWidget* content) -> QScrollArea* {
        auto* scroll = new QScrollArea();
        scroll->setWidget(content);
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        scroll->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
        return scroll;
    };

    // Variant that allows horizontal scroll. Used for panels with a wide
    // grid (Stream Panel's 10 columns) where compressing horizontally
    // would cause unreadable text / overlapping controls.
    auto makeScrollableHV = [](QWidget* content) -> QScrollArea* {
        auto* scroll = new QScrollArea();
        scroll->setWidget(content);
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
        scroll->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
        return scroll;
    };

    // Left dock: TX + Alarms — each individually scrollable, separated by
    // a draggable splitter so the user can resize the relative heights.
    auto* left_split = new QSplitter(Qt::Vertical);
    left_split->setHandleWidth(1);
    left_split->setChildrenCollapsible(false);
    left_split->addWidget(makeScrollable(tx_panel_));
    left_split->addWidget(makeScrollable(alarm_panel_));
    left_split->setStretchFactor(0, 3);
    left_split->setStretchFactor(1, 2);

    auto* left_dock = makeDock("Controls", left_split, Qt::LeftDockWidgetArea, 300);
    addDockWidget(Qt::LeftDockWidgetArea, left_dock);

    // Right dock: RX + Info + Link Budget, each in its own scroll area.
    auto* right_split = new QSplitter(Qt::Vertical);
    right_split->setHandleWidth(1);
    right_split->setChildrenCollapsible(false);
    right_split->addWidget(makeScrollable(rx_panel_));
    right_split->addWidget(makeScrollable(info_panel_));
    right_split->addWidget(makeScrollable(link_budget_panel_));
    right_split->setStretchFactor(0, 2);
    right_split->setStretchFactor(1, 2);
    right_split->setStretchFactor(2, 4);

    auto* right_dock = makeDock("Status", right_split, Qt::RightDockWidgetArea, 340);
    addDockWidget(Qt::RightDockWidgetArea, right_dock);

    // Bottom dock: multi-stream + scope side-by-side, both wrapped in a
    // horizontal splitter (resizable) and each scrollable.
    auto* stream_bar_split = new QSplitter(Qt::Horizontal);
    stream_bar_split->setHandleWidth(1);
    stream_bar_split->setChildrenCollapsible(false);
    // Stream panel has a wide 10-column grid; allow horizontal scroll
    // so columns keep their natural width rather than overlapping.
    stream_bar_split->addWidget(makeScrollableHV(stream_panel_));
    stream_bar_split->addWidget(scope_widget_);   // scope draws its own area
    stream_bar_split->setStretchFactor(0, 3);
    stream_bar_split->setStretchFactor(1, 2);

    auto* stream_bar_dock = makeDock("Streams + Scope", stream_bar_split,
                                      Qt::BottomDockWidgetArea, 360);
    stream_bar_dock->setMinimumHeight(200);  // 8 stream rows + header need room
    addDockWidget(Qt::BottomDockWidgetArea, stream_bar_dock);

    // Diagnostics dock: channel response, eye diagram, PLS status side-by-side.
    auto* diag_split = new QSplitter(Qt::Horizontal);
    diag_split->setHandleWidth(1);
    diag_split->setChildrenCollapsible(false);
    diag_split->addWidget(channel_widget_);
    diag_split->addWidget(eye_widget_);
    diag_split->addWidget(pls_widget_);
    diag_split->setStretchFactor(0, 3);
    diag_split->setStretchFactor(1, 3);
    diag_split->setStretchFactor(2, 2);
    auto* diag_dock = makeDock("Diagnostics", diag_split,
                                Qt::BottomDockWidgetArea, 360);
    diag_dock->setMinimumHeight(140);
    addDockWidget(Qt::BottomDockWidgetArea, diag_dock);

    // Tuning panel: AFC/AGC/RX gain/squelch controls — left dock.
    auto* tuning_dock = makeDock("Tuning", makeScrollable(tuning_panel_),
                                  Qt::LeftDockWidgetArea, 300);
    addDockWidget(Qt::LeftDockWidgetArea, tuning_dock);
    tabifyDockWidget(left_dock, tuning_dock);
    // Default to Controls being active over Tuning when the tab group
    // first appears — otherwise users land on AGC settings rather than
    // the primary TX controls.
    left_dock->raise();
}

QDockWidget* MainWindow::makeDock(const QString& title, QWidget* widget,
                                   Qt::DockWidgetArea /*area*/, int min_w) {
    auto* dock = new QDockWidget(title, this);
    dock->setWidget(widget);
    dock->setFeatures(QDockWidget::DockWidgetMovable |
                      QDockWidget::DockWidgetFloatable);
    dock->setMinimumWidth(min_w);
    dock->setObjectName(title);   // needed for restoreState()
    return dock;
}

// =========================================================================
// Menu Bar
// =========================================================================

void MainWindow::buildMenuBar() {
    // File
    auto* file_menu = menuBar()->addMenu("File");
    file_menu->addAction("New Config", [this]() {
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            QString why;
            if (!presetUsable(1, why)) {
                statusBar()->showMessage("New config refused: " + why, 8000);
                return;
            }
            state_.applyPreset(1);     // reset to Standard
        }
        // Outside the lock: refresh panels (info panel re-locks) and
        // notify the engine so the running DSP picks up the new config
        // (FFT/modcod/FEC). Without onConfigChanged the engine kept the
        // old topology and lost lock.
        tx_panel_->refreshFromState();
        info_panel_->refresh();
        refreshPresetLabel();
        engine_.onConfigChanged();
    });
    file_menu->addSeparator();
    file_menu->addAction("Save Config…", [this]() { saveConfigInteractive(); });
    file_menu->addAction("Load Config…", [this]() { loadConfigInteractive(); });
    file_menu->addSeparator();
    auto* iq_rec_action = file_menu->addAction("Start IQ recording…");
    auto* iq_stop_action = file_menu->addAction("Stop IQ recording");
    iq_stop_action->setEnabled(false);
    connect(iq_rec_action, &QAction::triggered, this,
            [this, iq_rec_action, iq_stop_action]() {
        QString path = QFileDialog::getSaveFileName(this,
            "Record IQ to WAV", QString(),
            "IQ WAV (*.wav);;All files (*)");
        if (path.isEmpty()) return;
        if (engine_.startIQRecording(path.toStdString())) {
            iq_rec_action->setEnabled(false);
            iq_stop_action->setEnabled(true);
            statusBar()->showMessage("IQ recording: " + path, 3000);
        } else {
            statusBar()->showMessage(QString::fromStdString(engine_.lastFileError()), 8000);
        }
    });
    connect(iq_stop_action, &QAction::triggered, this,
            [this, iq_rec_action, iq_stop_action]() {
        engine_.stopIQRecording();
        iq_rec_action->setEnabled(true);
        iq_stop_action->setEnabled(false);
        statusBar()->showMessage("IQ recording stopped", 3000);
    });
    // The engine ends a recording by itself when the rate changes or the disk
    // is full.
    connect(file_menu, &QMenu::aboutToShow, this, [this, iq_rec_action, iq_stop_action]() {
        iq_rec_action->setEnabled(!engine_.isIQRecording());
        iq_stop_action->setEnabled(engine_.isIQRecording());
    });
    file_menu->addAction("Replay IQ from WAV…", [this]() {
        QString path = QFileDialog::getOpenFileName(this,
            "Replay IQ", QString(), "IQ WAV (*.wav);;All files (*)");
        if (path.isEmpty()) return;
        if (engine_.startIQPlayback(path.toStdString())) {
            statusBar()->showMessage("Replaying IQ: " + path, 5000);
        } else {
            statusBar()->showMessage(QString::fromStdString(engine_.lastFileError()), 8000);
        }
    });
    file_menu->addAction("Stop IQ replay", [this]() {
        engine_.stopIQPlayback();
        statusBar()->showMessage("IQ replay stopped", 3000);
    });
    file_menu->addSeparator();
    // close(), not QApplication::quit(): quit() only leaves the event
    // loop. Qt 6.5+ happens to route it through closeAllWindows() so the
    // close event is still delivered, but nothing in this project pins a
    // minimum Qt6 version, and against 6.0-6.4 (or Qt 5) quit() is a bare
    // exit(0) that skips closeEvent — and with it the geometry, dock layout
    // and every UI preference saveUiPrefs() writes. close() delivers the
    // event on every Qt version.
    file_menu->addAction("Exit", this, [this]() { close(); });

    // Presets
    auto* preset_menu = menuBar()->addMenu("Presets");
    preset_menu->addAction("Manage Presets…", [this]() {
        PresetDialog dlg(state_, this);
        connect(&dlg, &PresetDialog::presetLoaded, [this]() {
            tx_panel_->refreshFromState();
            info_panel_->refresh();
            // The dialog applied a new preset to AppState; the running
            // engine must rebuild DSP for the new FFT/modcod/FEC.
            engine_.onConfigChanged();
            refreshPresetLabel();
        });
        dlg.exec();
    });
    QAction* preset_list_anchor = preset_menu->addSeparator();
    // Slot list is rebuilt on every menu open so renames and newly-saved
    // slots appear without a restart (it used to be built once at startup,
    // so "Save Here" into an empty slot never showed up). Labels are
    // 1-based to match the Ctrl+1..8 shortcuts.
    connect(preset_menu, &QMenu::aboutToShow,
            [this, preset_menu, preset_list_anchor]() {
        // Drop everything after the anchor separator.
        // removeAction() only unlists; the QAction stays parented to the
        // menu, so rebuilding on every open used to leak one action plus
        // one closure per slot per open, unbounded over a session.
        const auto actions = preset_menu->actions();
        bool past_anchor = false;
        for (QAction* a : actions) {
            if (past_anchor) {
                preset_menu->removeAction(a);
                a->deleteLater();
            }
            if (a == preset_list_anchor) past_anchor = true;
        }
        struct Row { size_t idx; QString label; };
        std::vector<Row> rows;
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            for (size_t i = 0; i < NUM_PRESETS; ++i) {
                if (!state_.presets[i].valid) continue;
                rows.push_back({i, QString("%1: %2\tCtrl+%1")
                                       .arg(i + 1)
                                       .arg(state_.presets[i].name)});
            }
        }
        for (const auto& row : rows) {
            const size_t i = row.idx;
            preset_menu->addAction(row.label, [this, i]() {
                {
                    std::lock_guard<std::mutex> lock(state_.mtx);
                    if (!state_.presets[i].valid) return;
                    QString why;
                    if (!presetUsable(static_cast<int>(i), why)) {
                        statusBar()->showMessage(
                            QString("Preset %1 not applied: %2").arg(i + 1).arg(why), 8000);
                        return;
                    }
                    state_.applyPreset(static_cast<int>(i));
                }
                tx_panel_->refreshFromState();
                info_panel_->refresh();
                engine_.onConfigChanged();
                refreshPresetLabel();
            });
        }
    });

    // Alarms
    auto* alarm_menu = menuBar()->addMenu("Alarms");
    alarm_menu->addAction("Configure…", [this]() {
        AlarmConfigDialog dlg(state_, this);
        dlg.exec();
    });
    alarm_menu->addAction("Acknowledge All", [this]() {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.acknowledgeAlarms();   // does not lock internally
    });
    // Clearing the log must also clear the list widget: AppState's
    // clearAlarmLog() does not bump alarm_log_revision, and AlarmPanel's
    // refresh short-circuits on that counter, so the menu item used to look
    // like a no-op while the panel's own button worked. Route both through
    // the panel, which owns the widget.
    alarm_menu->addAction("Clear Log", [this]() {
        if (alarm_panel_) alarm_panel_->clearLog();
    });

    // View
    auto* view_menu = menuBar()->addMenu("View");
    // Restore the dock arrangement captured at the end of the ctor, before
    // any saved state was applied. Removing the QSettings keys alone did
    // nothing visible and closeEvent wrote the same broken layout straight
    // back on exit.
    view_menu->addAction("Reset Layout", [this]() {
        UiSettings settings;
        settings.remove("geometry");
        settings.remove("windowState");
        if (!default_dock_state_.isEmpty()) restoreState(default_dock_state_);
        // Operate mode hides docks; restoring the pristine state shows them
        // all again, so drop the mode with them rather than leaving the menu
        // check contradicting the window. Forget the arrangement saved on
        // entering Operate mode first: leaving the mode would otherwise
        // restore it and undo the reset.
        pre_operate_state_.clear();
        if (auto* op = menuBar()->findChild<QAction*>("act_operate")) {
            if (op->isChecked()) op->setChecked(false);
        }
        resize(1680, 980);      // the constructor's default size
        statusBar()->showMessage("Dock layout reset to defaults", 3000);
    });
    view_menu->addSeparator();
    auto* mask_action = view_menu->addAction("Show FCC §73.319 mask");
    mask_action->setObjectName("act_mask");
    mask_action->setCheckable(true);
    connect(mask_action, &QAction::toggled, [this](bool on) {
        spectrum_widget_->setShowMask(on);
    });
    auto* clear_cursors = view_menu->addAction("Clear spectrum cursors");
    connect(clear_cursors, &QAction::triggered, [this]() {
        spectrum_widget_->clearCursors();
    });
    auto* evm_action = view_menu->addAction("Constellation EVM-detail mode");
    evm_action->setObjectName("act_evm");
    evm_action->setCheckable(true);
    connect(evm_action, &QAction::toggled, [this](bool on) {
        constellation_widget_->setEvmDetailMode(on);
    });
    // The widget also toggles the mode on left-click; without this the
    // shared QAction (which saveUiPrefs persists) would not follow, so a
    // click-enabled mode was dropped on restart and the next menu toggle
    // appeared to do nothing.
    connect(constellation_widget_, &ConstellationWidget::evmDetailModeChanged,
            evm_action, &QAction::setChecked);
    // The per-point nearest-reference search is only affordable up to 64
    // constellation points, so above 64-QAM the mode cannot run. Grey the
    // item out and say why instead of silently doing nothing. Re-evaluated
    // whenever the modulation changes.
    refreshEvmDetailAction();
    connect(tx_panel_, &TxPanel::configChanged,
            this, &MainWindow::refreshEvmDetailAction);
    connect(&bridge_, &DataBridge::presetsChanged,
            this, &MainWindow::refreshEvmDetailAction);

    view_menu->addSeparator();

    // --- Spectrum display options (all persisted) ---
    auto* autorange_action = view_menu->addAction("Spectrum auto range");
    autorange_action->setObjectName("act_autorange");
    autorange_action->setCheckable(true);
    autorange_action->setChecked(spectrum_widget_->autoRange());
    autorange_action->setToolTip(
        "Track the dB range to the live signal. Scrolling the spectrum "
        "switches to a fixed manual range; double-click the plot (or "
        "re-check this) to hand control back.");
    connect(autorange_action, &QAction::toggled, [this](bool on) {
        spectrum_widget_->setAutoRange(on);
    });
    // Wheel-zoom drops out of auto range; double-click re-enables. Keep
    // the menu check in sync with both.
    connect(spectrum_widget_, &SpectrumWidget::dbRangeChanged,
            [autorange_action](float, float) {
        autorange_action->setChecked(false);
    });
    connect(spectrum_widget_, &SpectrumWidget::autoRangeChanged,
            autorange_action, &QAction::setChecked);

    auto* peak_action = view_menu->addAction("Peak hold trace");
    peak_action->setObjectName("act_peakhold");
    peak_action->setCheckable(true);
    peak_action->setToolTip(
        "Overlay a slowly-decaying maximum trace (amber) over the live "
        "spectrum — catches transients and intermittent carriers.");
    connect(peak_action, &QAction::toggled, [this](bool on) {
        spectrum_widget_->setPeakHold(on);
    });

    auto* avg_action = view_menu->addAction("Trace averaging");
    avg_action->setObjectName("act_avg");
    avg_action->setCheckable(true);
    avg_action->setToolTip(
        "Exponential moving average of the spectrum trace — steadies the "
        "noise floor for eyeballing levels (the waterfall stays live).");
    connect(avg_action, &QAction::toggled, [this](bool on) {
        spectrum_widget_->setAveraging(on);
    });

    auto* cmap_menu = view_menu->addMenu("Waterfall colormap");
    auto* cmap_group = new QActionGroup(cmap_menu);
    cmap_group->setObjectName("grp_colormap");
    const char* cmap_names[] = {"Classic", "Turbo", "Viridis"};
    for (int ci = 0; ci < 3; ++ci) {
        auto* a = cmap_menu->addAction(cmap_names[ci]);
        a->setCheckable(true);
        a->setChecked(ci == spectrum_widget_->colormap());
        a->setData(ci);
        cmap_group->addAction(a);
    }
    connect(cmap_group, &QActionGroup::triggered, [this](QAction* a) {
        spectrum_widget_->setColormap(a->data().toInt());
    });

    view_menu->addSeparator();

    // Operate vs Engineer: progressive disclosure. The same QAction also
    // lives on the toolbar, so the two stay in sync for free.
    auto* operate_action = view_menu->addAction("Operate mode");
    operate_action->setObjectName("act_operate");
    operate_action->setCheckable(true);
    operate_action->setToolTip(
        "Hide the engineering docks (Tuning, Diagnostics, Streams + "
        "Scope) and keep the operating surface: spectrum, constellation, "
        "TX controls and status. Uncheck for the full cockpit.");
    connect(operate_action, &QAction::toggled, [this](bool on) {
        setOperateMode(on);
    });

    view_menu->addSeparator();
    auto* theme_action = view_menu->addAction("Light Theme");
    theme_action->setObjectName("act_theme");
    theme_action->setCheckable(true);
    theme_action->setToolTip(
        "Switch the whole UI — panels, dialogs and the custom-painted "
        "instruments (spectrum, constellation, eye, scope, meters) — to a "
        "light palette. Signal colours stay the same in both themes.");
    connect(theme_action, &QAction::toggled, this, [this](bool light) {
        applyTheme(light);
    });
    view_menu->addSeparator();
    view_menu->addAction("Export Spectrum PNG…",
                          QKeySequence("Ctrl+E"),
                          this,
                          &MainWindow::exportSpectrumPNG);

    // Engine
    auto* engine_menu = menuBar()->addMenu("Engine");
    engine_menu->setToolTipsVisible(true);

    auto* start_action = engine_menu->addAction("Start Engine", [this]() {
        engine_.startup();
    });
    auto* stop_action = engine_menu->addAction("Stop Engine", [this]() {
        engine_.shutdown();
    });
    engine_menu->addSeparator();

    auto* orbgrand_action = engine_menu->addAction("Use ORBGRAND Decoder");
    orbgrand_action->setObjectName("act_orbgrand");
    orbgrand_action->setCheckable(true);
    // Seed from the engine's own default rather than a literal, so the menu
    // cannot drift from AudioEngineConfig again.
    orbgrand_action->setChecked(engine_.engineConfig().use_orbgrand);
    orbgrand_action->setToolTip(
        "A guessing decoder for short, high-rate codes. Not available on "
        "this air interface yet: the setting is kept and has no effect.");
    connect(orbgrand_action, &QAction::toggled, [this](bool on) {
        auto cfg = engine_.engineConfig();
        cfg.use_orbgrand = on;
        engine_.setEngineConfig(cfg);
        statusBar()->showMessage(
            on ? "ORBGRAND is not available on this air interface yet; the decoder stays as it is"
               : "Decoder: layered min-sum BP", 5000);
    });

    auto* awgn_action = engine_menu->addAction("Loopback AWGN (Es/N0 20 dB)");
    awgn_action->setObjectName("act_awgn20");
    awgn_action->setCheckable(true);
    awgn_action->setChecked(false);
    awgn_action->setToolTip(
        "Add white Gaussian noise to the loopback at Es/N0 = 20 dB: energy "
        "per data-subcarrier symbol over the noise density in the occupied "
        "band, at the demodulator input. This is not a per-sample SNR.");
    connect(awgn_action, &QAction::toggled, [this](bool on) {
        auto cfg = engine_.engineConfig();
        cfg.loopback_snr = on ? 20.f : -1.f;
        engine_.setEngineConfig(cfg);
        statusBar()->showMessage(
            on ? "Loopback: AWGN at Es/N0 20 dB"
               : "Loopback: noiseless channel", 3000);
    });

    engine_menu->addSeparator();

    auto* mmse_action = engine_menu->addAction("MMSE Channel Estimation");
    mmse_action->setObjectName("act_mmse");
    mmse_action->setCheckable(true);
    // Same rule as ORBGRAND: the engine config owns the default.
    mmse_action->setChecked(engine_.engineConfig().use_mmse);
    mmse_action->setToolTip(
        "Adds the Wiener/MMSE channel estimator. Each preamble then picks, "
        "for that burst, whichever of the Wiener filter and the local pilot "
        "interpolator reconstructs the preamble's channel better. The Wiener "
        "filter wins on long echoes (FFT 256, an echo 6 dB down 16 samples "
        "late: -31.7 dB EVM against -8.2 dB); the local interpolator wins on "
        "short echoes at high SNR (4 samples, 35 dB: -34.6 dB against "
        "-29.2 dB). Off: local pilot interpolation only. Costs one matrix "
        "solve per allocation change and per preamble SNR change.");
    connect(mmse_action, &QAction::toggled, [this](bool on) {
        auto cfg = engine_.engineConfig();
        cfg.use_mmse = on;
        engine_.setEngineConfig(cfg);
        engine_.onConfigChanged();  // needs DSP re-init
        statusBar()->showMessage(
            on ? "Channel Est: Wiener or local, chosen per preamble"
               : "Channel Est: LS + pilot interpolation", 3000);
    });

    auto* dd_action = engine_menu->addAction("Decision-Directed Channel Est.");
    dd_action->setObjectName("act_dd");
    dd_action->setCheckable(true);
    dd_action->setChecked(false);
    dd_action->setToolTip(
        "Uses the data symbols it has decided as extra references between "
        "the pilots. Not available on this air interface yet: the setting is "
        "kept and has no effect.");
    connect(dd_action, &QAction::toggled, [this](bool on) {
        auto cfg = engine_.engineConfig();
        cfg.use_dd_chest = on;
        engine_.setEngineConfig(cfg);
        statusBar()->showMessage(
            on ? "Decision-directed estimation is not available on this air interface yet"
               : "Channel Est: Pilot only", 5000);
    });

    auto* bicm_action = engine_menu->addAction("BICM-ID (Iterative Demap)");
    bicm_action->setObjectName("act_bicm");
    bicm_action->setCheckable(true);
    bicm_action->setChecked(false);
    bicm_action->setToolTip(
        "Goes back and forth between the demapper and the decoder. Not "
        "available on this air interface yet: the setting is kept and has "
        "no effect.");
    connect(bicm_action, &QAction::toggled, [this](bool on) {
        auto cfg = engine_.engineConfig();
        cfg.use_bicm_id = on;
        engine_.setEngineConfig(cfg);
        statusBar()->showMessage(
            on ? "Iterative demapping is not available on this air interface yet"
               : "Decoder: layered min-sum BP", 5000);
    });

    engine_menu->addSeparator();

    auto* papr_action = engine_menu->addAction("PAPR Reduction (TR)");
    papr_action->setObjectName("act_papr");
    papr_action->setCheckable(true);
    papr_action->setChecked(false);
    connect(papr_action, &QAction::toggled, [this](bool on) {
        auto cfg = engine_.engineConfig();
        cfg.papr.enabled = on;
        cfg.papr.target_papr_db = 7.0f;
        cfg.papr.max_iterations = 8;
        cfg.papr.reserve_fraction = 0.05f;
        engine_.setEngineConfig(cfg);
        {
            // The reserved subcarriers carry no data, so the readouts count them.
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.papr_reserve_fraction = on ? cfg.papr.reserve_fraction : 0.f;
        }
        engine_.onConfigChanged();
        if (info_panel_)        info_panel_->refresh();
        if (link_budget_panel_) link_budget_panel_->recompute();
        statusBar()->showMessage(
            on ? "PAPR: Tone Reservation (7 dB target)"
               : "PAPR: Disabled", 3000);
    });

    auto* hier_action = engine_menu->addAction("Hierarchical Modulation…");
    hier_action->setToolTip(
        "Two layers in one constellation, one for near and one for far "
        "receivers. Not available on this air interface yet: with it on, "
        "nothing is sent or received.");
    connect(hier_action, &QAction::triggered,
            this, &MainWindow::openHierarchicalDialog);

    auto* vcm_action = engine_menu->addAction("VCM Stereo Schedule");
    vcm_action->setCheckable(true);
    vcm_action->setChecked(false);
    vcm_action->setToolTip(
        "Two modes taking turns. Not available on this air interface yet: the "
        "carrier sends one mode.");
    connect(vcm_action, &QAction::toggled, [this](bool on) {
        auto cfg = engine_.engineConfig();
        if (on) {
            cfg.vcm = gw::createStereoVCM(
                gw::Modulation::QPSK, gw::FECRate::Rate_1_2,
                gw::Modulation::QAM64, gw::FECRate::Rate_3_4,
                2, 2);
        } else {
            cfg.vcm.enabled = false;
        }
        engine_.setEngineConfig(cfg);
        engine_.onConfigChanged();
        statusBar()->showMessage(
            on ? "VCM is not available on this air interface yet; the carrier sends one mode"
               : "VCM: off", 5000);
    });

    (void)start_action;
    (void)stop_action;

    engine_menu->addSeparator();
    engine_menu->addAction("Audio Devices…", this,
                            &MainWindow::showDeviceDialog);

    // Help
    auto* help_menu = menuBar()->addMenu("Help");
    auto* user_guide = help_menu->addAction("User Guide");
    user_guide->setShortcut(QKeySequence::HelpContents);  // F1
    connect(user_guide, &QAction::triggered, [this]() {
        auto* h = new HelpDialog(this);
        h->setAttribute(Qt::WA_DeleteOnClose);
        h->showTab(0);
        h->show();
    });
    help_menu->addAction("Welcome Tour…", [this]() { showWelcomeTour(); });
    help_menu->addAction("RF / DSP Concepts", [this]() {
        auto* h = new HelpDialog(this);
        h->setAttribute(Qt::WA_DeleteOnClose);
        h->showTab(1);
        h->show();
    });
    help_menu->addAction("Keyboard Shortcuts", [this]() {
        auto* h = new HelpDialog(this);
        h->setAttribute(Qt::WA_DeleteOnClose);
        h->showTab(2);
        h->show();
    });
    help_menu->addAction("Troubleshooting", [this]() {
        auto* h = new HelpDialog(this);
        h->setAttribute(Qt::WA_DeleteOnClose);
        h->showTab(3);
        h->show();
    });
    help_menu->addSeparator();
    help_menu->addAction("About Groundwave", this, &MainWindow::showAboutDialog);
}

// =========================================================================
// Status Bar
// =========================================================================

void MainWindow::buildStatusBar() {
    status_sync_ = new QLabel("○ Searching...");
    status_sync_->setStyleSheet("color:#FF9F0A;font-size:11px;");
    status_sync_->setMinimumWidth(90);
    status_sync_->setToolTip(
        "What is being received: Searching..., Signal found, acquiring..., "
        "the mode (modulation and code rate), or Signal found, too weak. "
        "Green = receiving; amber = no lock yet; red = too weak.");

    status_snr_ = new QLabel("SNR  —");
    status_snr_->setStyleSheet("color:#8E8E93;font-size:11px;"
                               "font-family:'SF Mono',Menlo,'DejaVu Sans Mono',monospace;");
    status_snr_->setMinimumWidth(90);
    status_snr_->setToolTip("Post-equalization signal-to-noise ratio "
                             "estimate from pilot residuals.");

    // Engine state — TX/RX frame counters so the user can SEE the engine
    // working. "TX 0  RX 0" while nothing's transmitting; counters tick
    // up at ~30 fps once TX is enabled. Green when frames are flowing,
    // amber if engine is running but no frames, red if engine is stopped.
    status_engine_ = new QLabel("ENGINE — starting…");
    status_engine_->setStyleSheet("color:#FF9F0A;font-size:11px;"
                                   "font-family:'SF Mono',Menlo,'DejaVu Sans Mono',monospace;");
    status_engine_->setMinimumWidth(150);
    status_engine_->setToolTip(
        "Engine state and frame counters. Frames TX = encoded and "
        "transmitted; Frames RX = decoded with valid CRC. Both should "
        "tick up rapidly when TX is enabled in loopback mode.");

    // Audio-monitor health. It used to be built green with a tooltip
    // promising red on failure, and nothing ever changed it, so the one
    // indicator built to diagnose silence asserted success whenever the
    // playback device failed to open. It now follows the engine's
    // EngineStatus::monitor_state (see the statsUpdated handler): hidden
    // while the monitor is not started, green when running, red when it
    // failed to open or was lost.
    status_audio_ = new QLabel;
    setAudioMonitorIndicator(0);

    status_preset_ = new QLabel(QStringLiteral("Custom"));

    // Engine health: max/avg tick latency over recent window. Watch this
    // when the GUI feels sluggish — if max climbs above ~50 ms, the engine
    // thread is bursty and we're contending for something.
    status_tick_ = new QLabel("eng max 0.0 ms");
    status_tick_->setStyleSheet("color:#48484E;font-size:11px;"
                                "font-family:'SF Mono',Menlo,'DejaVu Sans Mono',monospace;");

    statusBar()->addWidget(status_sync_);
    statusBar()->addWidget(new QLabel("  "));
    statusBar()->addWidget(status_snr_);
    statusBar()->addWidget(new QLabel("  "));
    statusBar()->addWidget(status_engine_);
    statusBar()->addPermanentWidget(status_audio_);
    statusBar()->addPermanentWidget(new QLabel("  "));
    statusBar()->addPermanentWidget(status_tick_);
    statusBar()->addPermanentWidget(new QLabel("  "));
    statusBar()->addPermanentWidget(status_preset_);
    statusBar()->addPermanentWidget(new QLabel("  "));

    // Colour every label that carries an inline stylesheet through the
    // theme tokens, and seed the preset name from AppState.
    restyleStatusBar();
    refreshPresetLabel();
}

// =========================================================================
// Session persistence
// =========================================================================

QString MainWindow::sessionFilePath() const {
    QString dir;
    if (QSettings::defaultFormat() != QSettings::NativeFormat) {
        // The application moved its settings store (the walker points it at a
        // scratch directory); the session file goes beside it, never into the
        // operator's real per-user location.
        dir = QFileInfo(UiSettings().fileName()).absolutePath();
    } else {
        dir = QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation);
    }
    if (dir.isEmpty()) return {};
    return QDir(dir).filePath(QStringLiteral("session.json"));
}

void MainWindow::loadSessionAtStart() {
    const QString path = sessionFilePath();
    if (path.isEmpty()) return;
    LoadResult r;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        r = loadSessionState(state_, path.toStdString());
    }
    QString notice;
    // What the last exit could not save (see saveSessionAtExit). Shown once.
    QString unsaved;
    {
        const QString np = path + QStringLiteral(".notice");
        QFile nf(np);
        if (nf.open(QIODevice::ReadOnly)) {
            unsaved = QString::fromUtf8(nf.readAll()).trimmed();
            nf.close();
            QFile::remove(np);
        }
    }
    switch (r.status) {
    case LoadResult::Status::NoFile:
        if (unsaved.isEmpty()) return;
        break;
    case LoadResult::Status::Loaded:
        if (!r.notes.empty())
            notice = QString("Session restored with %1 correction(s); first: %2")
                         .arg(r.notes.size())
                         .arg(QString::fromStdString(r.notes.front()));
        break;
    case LoadResult::Status::Refused: {
        // State is untouched (defaults). Move the file aside so exit does not
        // overwrite what the user may want to recover.
        // An earlier refused file is never replaced: take the first free
        // name (session.json.refused, then .refused.1, .refused.2, ...).
        QString aside = path + QStringLiteral(".refused");
        for (int n = 1; QFileInfo::exists(aside) && n < 1000; ++n)
            aside = path + QStringLiteral(".refused.") + QString::number(n);
        const bool moved = !QFileInfo::exists(aside) && QFile::rename(path, aside);
        if (!moved) session_save_blocked_ = true;
        notice = QString("Saved session not loaded, starting with defaults: %1 (%2)")
                     .arg(QString::fromStdString(r.message),
                          moved ? QString("the file was kept as %1")
                                      .arg(QFileInfo(aside).fileName())
                                : QString("the file was left in place and will not be overwritten"));
        break;
    }
    }
    if (!unsaved.isEmpty()) {
        notice = notice.isEmpty() ? unsaved : unsaved + QStringLiteral("  ") + notice;
    }
    // Panels mirror AppState; the engine has not started, so no rebuild.
    if (r.status == LoadResult::Status::Loaded) {
        tx_panel_->refreshFromState();
        link_budget_panel_->refreshFromState();
        tuning_panel_->refreshFromState();
        stream_panel_->refreshFromState();
        info_panel_->refresh();
        refreshPresetLabel();
    }
    if (!notice.isEmpty()) {
        // Non-blocking, and after the window and the engine have settled so
        // the first status message does not replace it at once.
        QTimer::singleShot(800, this, [this, notice]() {
            statusBar()->showMessage(notice, 20000);
        });
    }
}

void MainWindow::saveSessionAtExit() {
    if (session_save_blocked_) return;
    const QString path = sessionFilePath();
    if (path.isEmpty()) return;
    if (!QDir().mkpath(QFileInfo(path).absolutePath())) {
        const QString why = QStringLiteral("could not create ") +
                            QFileInfo(path).absolutePath();
        qWarning("Session not saved: %s", qPrintable(why));
        statusBar()->showMessage("Session not saved: " + why, 8000);
        return;
    }
    bool ok;
    std::string err;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        ok = saveSessionState(state_, path.toStdString(), err);
    }
    const QString notice_path = path + QStringLiteral(".notice");
    if (ok) {
        QFile::remove(notice_path);   // a stale report from an earlier exit
    } else {
        // saveSessionState wrote nothing: the session file from the earlier
        // run is untouched. Exit goes on, so leave the reason beside it for
        // the next start to show (the window is closing, and a GUI build has
        // no console).
        const QString why = QString::fromStdString(err);
        qWarning("Session not saved: %s", qPrintable(why));
        statusBar()->showMessage("Session not saved: " + why, 8000);
        const QString text =
            QStringLiteral("Your last session could not be saved: ") + why +
            QStringLiteral(" The session file from before that run was kept.");
        QFile nf(notice_path);
        if (!nf.open(QIODevice::WriteOnly | QIODevice::Truncate) ||
            nf.write(text.toUtf8()) < 0) {
            qWarning("Session notice not written to %s", qPrintable(notice_path));
        }
    }
}

bool MainWindow::presetUsable(int slot, QString& why) const {
    if (slot < 0 || slot >= static_cast<int>(NUM_PRESETS)) return true;
    const PresetConfig& pc = state_.presets[static_cast<size_t>(slot)];
    if (!pc.valid) return true;
    // Preset slots are guard-based (applyPreset clears the plan), so the
    // numerology is checked too.
    std::vector<std::string> errors;
    OFDMParams o = pc.ofdm; FrameParams f = pc.frame; ModemConfig m = pc.modem;
    validateParams(o, f, m, "", errors, false);
    if (!errors.empty()) {
        why = QString::fromStdString(errors.front());
        return false;
    }
    // The carrier keeps its pinned preamble across a preset; a preset whose
    // modes need more than the pin allows is not applied.
    const std::string pin = presetPinProblem(state_, slot);
    if (!pin.empty()) {
        why = QString::fromStdString(pin);
        return false;
    }
    return true;
}

// =========================================================================
// Close
// =========================================================================

void MainWindow::closeEvent(QCloseEvent* e) {
    engine_.shutdown();
    bridge_.stop();
    UiSettings settings;
    settings.setValue("geometry",    saveGeometry());
    settings.setValue("windowState", saveState());
    saveUiPrefs();
    saveSessionAtExit();
    QMainWindow::closeEvent(e);
}

// =========================================================================
// Keyboard Shortcuts
// =========================================================================

void MainWindow::buildKeyboardShortcuts() {
    // F5 — TX toggle
    auto* tx_toggle = new QShortcut(QKeySequence(Qt::Key_F5), this);
    connect(tx_toggle, &QShortcut::activated, [this]() {
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.tx_enabled = !state_.tx_enabled;
        }
        tx_panel_->refreshFromState();
        announceTx();
    });

    // Ctrl+1..Ctrl+8 — Preset recall. Slot N maps to Ctrl+(N+1) so all 8
    // presets are reachable AND the toast label matches the key (previously
    // the F1+i scheme collided with F1=Help / F5=TX, leaving presets 0 and 4
    // unreachable, and the label index didn't match the key). Ctrl+1..8 don't
    // collide with Help/TX/engine (F-keys) or save/load (Ctrl+S/O). Preset
    // apply mutates ofdm/frame/modem under the state mutex, then the GUI
    // thread refreshes panels OUTSIDE the lock (info panel takes the lock
    // itself, so we must not hold it during refresh).
    for (int i = 0; i < static_cast<int>(NUM_PRESETS); ++i) {
        auto* sc = new QShortcut(QKeySequence(QString("Ctrl+%1").arg(i + 1)), this);
        connect(sc, &QShortcut::activated, [this, i]() {
            QString preset_name;
            {
                std::lock_guard<std::mutex> lock(state_.mtx);
                if (!state_.presets[static_cast<size_t>(i)].valid) return;
                QString why;
                if (!presetUsable(i, why)) {
                    statusBar()->showMessage(
                        QString("Preset %1 not applied: %2").arg(i + 1).arg(why), 8000);
                    return;
                }
                state_.applyPreset(i);
                preset_name  = QString::fromUtf8(
                    state_.presets[static_cast<size_t>(i)].name);
            }
            // Outside the lock: refresh widgets and notify engine.
            tx_panel_->refreshFromState();
            info_panel_->refresh();
            engine_.onConfigChanged();
            refreshPresetLabel();
            statusBar()->showMessage(
                QString("Preset %1: %2").arg(i + 1).arg(preset_name), 2000);
        });
    }

    // F9 — Start engine
    auto* start_sc = new QShortcut(QKeySequence(Qt::Key_F9), this);
    connect(start_sc, &QShortcut::activated, [this]() {
        engine_.startup();
        statusBar()->showMessage("Engine started", 2000);
    });

    // F10 — Stop engine
    auto* stop_sc = new QShortcut(QKeySequence(Qt::Key_F10), this);
    connect(stop_sc, &QShortcut::activated, [this]() {
        engine_.shutdown();
        statusBar()->showMessage("Engine stopped", 2000);
    });

    // Ctrl+S / Ctrl+O — same code paths as the File menu (locked + full
    // panel refresh); the previous shortcut copies bypassed the state lock
    // (a data race against the engine tick) and skipped the post-load
    // cleanup + refreshes.
    auto* save_sc = new QShortcut(QKeySequence("Ctrl+S"), this);
    connect(save_sc, &QShortcut::activated, [this]() { saveConfigInteractive(); });
    auto* load_sc = new QShortcut(QKeySequence("Ctrl+O"), this);
    connect(load_sc, &QShortcut::activated, [this]() { loadConfigInteractive(); });
}

// =========================================================================
// Config save/load (File menu + Ctrl+S/Ctrl+O)
// =========================================================================

// =========================================================================
// What a keyed transmitter is doing
// =========================================================================

void MainWindow::announceTx() {
    tx_said_ = TxSaid::Nothing;   // say it again, whatever it is
    tx_progress_.restart();
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        tx_frames_seen_ = state_.stats.frames_tx;
    }
    watchTx();
}

void MainWindow::watchTx() {
    bool on;
    uint64_t frames;
    int radio;
    QString mode, engine_refusal;
    LinkRateInputs in;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        on     = state_.tx_enabled;
        frames = state_.stats.frames_tx;
        radio  = state_.engine_status.radio_audio_state;
        engine_refusal = QString::fromStdString(state_.engine_status.link_refusal);
        mode = QString("%1 / %2").arg(
            QString::fromUtf8(modulationName(state_.ofdm.modulation)),
            QString::fromUtf8(fecRateName(state_.frame.fec_rate)));
        in = linkRateInputs(state_);
    }
    // The readouts are redrawn when what the engine refuses changes.
    if (engine_refusal != link_refusal_seen_) {
        link_refusal_seen_ = engine_refusal;
        if (engine_refusal.isEmpty()) tx_progress_.restart();   // counted from its end
        info_panel_->refresh();
        link_budget_panel_->recompute();
    }
    if (!on) {
        tx_panel_->setTxBlocked(QString());
        // Said after the key only: a transmitter switched off by loading a
        // file has its own message.
        if (tx_said_ == TxSaid::Nothing)
            statusBar()->showMessage(QString("TX OFF  ·  %1 stays loaded").arg(mode), 3000);
        tx_said_ = TxSaid::Off;
        return;
    }
    const bool sent = frames != tx_frames_seen_;
    tx_frames_seen_ = frames;
    if (sent || !tx_progress_.isValid()) tx_progress_.restart();

    QString why;
    bool refused = true;   // false: nothing is known against it
    if (engine_.isStarting()) {
        why = "the engine is starting.";
    } else if (!engine_.isRunning()) {
        why = "the engine is stopped. Press F9 to start it.";
    } else if (radio == 2) {
        why = "the audio device stopped. Check its connection.";
    } else if (radio == 3) {
        why = "the audio output is not taking samples. Choose another device.";
    } else {
        refused = false;
        if (!sent) {
            // The rate function refuses what the settings alone rule out; the
            // engine keeps what only it can tell.
            const LinkRate rate = carrierLinkRate(in, 0);
            if (!rate.ok) {
                why = QString::fromStdString(rate.refusal);
                refused = true;
            } else {
                if (tx_refused_) tx_progress_.restart();   // the refusal ended just now
                // Up to one frame passes between two frames going out.
                const qint64 limit_ms = 10000 + static_cast<qint64>(rate.frame_s * 1000.0);
                const qint64 waited = tx_progress_.elapsed();
                // A second lets a corrected setting reach the engine.
                if (!engine_refusal.isEmpty() && waited > 1000)
                    why = engine_refusal;
                else if (waited > limit_ms)
                    why = QString("no frame has gone out for %1 s. See the Info panel.")
                              .arg(limit_ms / 1000);
            }
        }
    }
    // The time without a frame counts from the end of a refusal or a stop.
    if (!refused && tx_refused_) tx_progress_.restart();
    tx_refused_ = refused;
    tx_panel_->setTxBlocked(why);
    if (!why.isEmpty()) {
        if (tx_said_ != TxSaid::Blocked || why != tx_why_)
            statusBar()->showMessage("TX ON, but nothing is sent: " + why, 8000);
        tx_said_ = TxSaid::Blocked;
        tx_why_  = why;
    } else if (sent) {
        if (tx_said_ != TxSaid::Sending)
            statusBar()->showMessage(QString("TX ON  ·  %1  ·  transmitting").arg(mode), 3000);
        tx_said_ = TxSaid::Sending;
    } else if (tx_said_ == TxSaid::Nothing) {
        statusBar()->showMessage(QString("TX ON  ·  %1  ·  starting").arg(mode), 3000);
        tx_said_ = TxSaid::Quiet;
    }
}

void MainWindow::saveConfigInteractive() {
    QString path = QFileDialog::getSaveFileName(
        this, "Save Configuration", "groundwave_config.json",
        "JSON Files (*.json)");
    if (path.isEmpty()) return;
    saveConfigTo(path);
}

bool MainWindow::saveConfigTo(const QString& path) {
    // The engine takes the state lock several times a tick: copy under it and
    // write outside it, so a slow folder does not stop the transmitter.
    auto copy = std::make_unique<AppState>();
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        detail::copyConfigFields(*copy, state_);
    }
    if (test_before_disk_) test_before_disk_();
    std::string err;
    if (gw::saveConfigToFile(*copy, path.toStdString(), &err)) {
        statusBar()->showMessage("Config saved: " + path, 3000);
        return true;
    }
    // The write is atomic (temp file + rename), so a failure means nothing
    // was overwritten — but the user still needs the reason, not "Save
    // failed!".
    const QString why = err.empty()
        ? QStringLiteral("the file could not be written")
        : QString::fromStdString(err);
    statusBar()->showMessage("Save failed: " + why, 6000);
    QMessageBox::warning(this, "Save failed",
                          QString("Could not save %1.\n\n%2").arg(path, why));
    return false;
}

void MainWindow::loadConfigInteractive() {
    QString path = QFileDialog::getOpenFileName(
        this, "Load Configuration", "",
        "JSON Files (*.json)");
    if (path.isEmpty()) return;
    loadConfigFrom(path);
}

bool MainWindow::loadConfigFrom(const QString& path) {
    bool ok;
    // The loader clamps out-of-range fields and reports each repair. A
    // config that loaded with fields silently clamped used to look
    // identical to one that loaded clean.
    std::vector<std::string> messages;
    bool tx_was_on = false;
    {
        // Read and check the file into a copy with the lock free (the disk may
        // be slow), then put the result in place under it.
        auto copy = std::make_unique<AppState>();
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            detail::copyConfigFields(*copy, state_);
        }
        if (test_before_disk_) test_before_disk_();
        ok = gw::loadConfigFromFile(path.toStdString(), *copy, &messages);
        std::lock_guard<std::mutex> lock(state_.mtx);
        tx_was_on = state_.tx_enabled;
        if (ok) {
            detail::copyConfigFields(state_, *copy);
            state_.tx_enabled = false;
        }
        // A configuration never keys the transmitter: the loader leaves
        // tx_enabled false. Hold it to that here as well, on the load path
        // and nowhere else, so a regression in the loader cannot transmit.
        if (ok && state_.tx_enabled) {
            state_.tx_enabled = false;
            messages.push_back("transmit was switched on by the file; it is off");
        }
        if (ok) {
            // Clear stale live visualization/measurements so the display
            // doesn't show the previous config's constellation/levels/sync
            // until new frames flow under the loaded config.
            state_.constellation.clear();
            state_.stats = ModemStats{};
        }
    }
    // Refresh panels OUTSIDE the lock (they re-lock state_.mtx). ALL
    // panels that mirror AppState must refresh — the tuning and stream
    // panels were missed before, so their next user touch wrote stale
    // widget values back over the just-loaded config.
    if (ok) {
        tx_panel_->refreshFromState();
        link_budget_panel_->refreshFromState();
        tuning_panel_->refreshFromState();
        stream_panel_->refreshFromState();
        info_panel_->refresh();
        refreshPresetLabel();
        engine_.onConfigChanged();
        if (messages.empty()) {
            statusBar()->showMessage(
                tx_was_on ? "Config loaded: " + path + "  (TX is off; switch it on again)"
                          : "Config loaded: " + path, 5000);
        } else {
            statusBar()->showMessage(
                QString("Config loaded with %1 correction(s): %2")
                    .arg(messages.size()).arg(path), 6000);
            QStringList lines;
            for (const auto& m : messages)
                lines << QString::fromStdString(m);
            QMessageBox::information(
                this, "Configuration adjusted",
                QString("%1 was loaded, but these fields were out of range "
                        "and have been corrected:\n\n• %2")
                    .arg(path, lines.join("\n• ")));
        }
    } else {
        QString why = QStringLiteral("the file could not be read or parsed");
        if (!messages.empty()) why = QString::fromStdString(messages.front());
        statusBar()->showMessage("Load failed: " + why, 6000);
        QMessageBox::warning(this, "Load failed",
                              QString("Could not load %1.\n\n%2")
                                  .arg(path, why));
    }
    return ok;
}

// =========================================================================
// Export Spectrum/Waterfall as PNG
// =========================================================================

void MainWindow::exportSpectrumPNG() {
    if (!spectrum_widget_) return;

    QString path = QFileDialog::getSaveFileName(
        this, "Export Spectrum", "spectrum.png",
        "PNG Images (*.png);;All Files (*)");
    if (path.isEmpty()) return;

    // The spectrum is a QOpenGLWidget: QWidget::render() can't see the GL
    // framebuffer (the waterfall would export black). grabFramebuffer()
    // returns the composed FBO — GL quad and QPainter overlays together —
    // already at device-pixel resolution.
    QImage img = spectrum_widget_->grabFramebuffer();

    if (!img.isNull() && img.save(path, "PNG")) {
        statusBar()->showMessage("Exported: " + path, 3000);
    } else {
        statusBar()->showMessage("Export failed!", 3000);
    }
}

// =========================================================================
// Enhanced About Dialog
// =========================================================================

void MainWindow::openHierarchicalDialog() {
    // Non-modal tool palette (see showDeviceDialog): configure layers
    // while watching the constellation/hier-flow react.
    if (hier_dlg_) {
        hier_dlg_->raise();
        hier_dlg_->activateWindow();
        // Re-sync the TX panel's Hier indicator with AppState on this path
        // too — accepted/rejected are not the only ways back here.
        if (tx_panel_) tx_panel_->refreshFromState();
        return;
    }
    // Seed the dialog from the engine's current hier config (the engine
    // is authoritative for what's actually running).
    auto* dlg = new gw::HierarchicalDialog(engine_.engineConfig(), this);
    hier_dlg_ = dlg;
    dlg->setWindowFlag(Qt::Tool);
    dlg->setAttribute(Qt::WA_DeleteOnClose);
    connect(dlg, &QDialog::accepted, this, [this, dlg]() {
        auto cfg = dlg->engineConfig();
        // Push to engine (triggers initDSP rebuild on next sync).
        engine_.setEngineConfig(cfg);
        // Mirror into AppState so panels (TX, LinkBudget) see the new
        // config. Done under the state mutex.
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.hier = cfg.hier;
        }
        engine_.onConfigChanged();
        if (tx_panel_)         tx_panel_->refreshFromState();
        if (link_budget_panel_) link_budget_panel_->recompute();
        if (info_panel_)        info_panel_->refresh();
        QString summary;
        if (!cfg.hier.enabled) {
            summary = "Hierarchical: Disabled";
        } else {
            summary = QString("Hierarchical: %1 (α=%2)")
                          .arg(QString::fromUtf8(
                                   gw::hierarchicalModeName(cfg.hier.mode)))
                          .arg(cfg.hier.alpha, 0, 'f', 2);
        }
        statusBar()->showMessage(summary, 4000);
    });
    // On Cancel re-read the unchanged state, so the TX panel's Hier
    // indicator and status line match what is configured.
    connect(dlg, &QDialog::rejected, this, [this]() {
        if (tx_panel_) tx_panel_->refreshFromState();
    });
    dlg->show();
}

void MainWindow::showAboutDialog() {
    auto* dlg = new QDialog(this);
    dlg->setWindowTitle("About Groundwave");
    dlg->setMinimumSize(480, 420);
    dlg->setAttribute(Qt::WA_DeleteOnClose);

    auto* l = new QVBoxLayout(dlg);
    l->setContentsMargins(28, 28, 28, 28);
    l->setSpacing(8);

    // Title
    auto* title = new QLabel(QString("Groundwave  v%1.%2.%3")
        .arg(GW_VERSION_MAJOR).arg(GW_VERSION_MINOR).arg(GW_VERSION_PATCH));
    title->setStyleSheet(
        QString("font-size: 22px; font-weight: 200; color: %1; "
                "letter-spacing: 1px;").arg(style::textMain().name()));
    l->addWidget(title);

    // Subtitle
    auto* sub = new QLabel("Digital voice, down to earth\nDigital audio over FM SCA — open OFDM, open codecs");
    // Foreground-only colours come from the theme tokens: an inline colour
    // outranks the light sheet, and a near-white one on the light dialog
    // ground is unreadable.
    sub->setStyleSheet(QString("color: %1; font-size: 13px; line-height: 1.4;")
                           .arg(style::textDim().name()));
    l->addWidget(sub);

    l->addSpacing(12);

    // Build info
    auto* info = new QLabel(QString(
        "Build:  %1\n"
        "Framework:  Qt %2 · C++17\n\n"
        "Features:\n"
        "  BPSK → 4096-QAM  ·  LDPC FEC 1/4 → 9/10\n"
        "  Layered min-sum decoder  ·  MMSE + Wiener channel estimate\n"
        "  PAPR tone reservation\n"
        "  Opus audio codec\n"
        "  SNR/link budget  ·  FM SCA channel model")
        .arg(GW_BUILD_DATE)
        .arg(QT_VERSION_STR));
    info->setStyleSheet(
        "color: " + style::textDim().name() + "; font-size: 11px; "
        "font-family: 'SF Mono', Menlo, 'DejaVu Sans Mono', monospace; "
        "line-height: 1.5;");
    l->addWidget(info);

    l->addStretch();

    // Shortcuts reference
    auto* shortcuts = new QLabel(
        "Shortcuts:  Ctrl+1-8 Presets · F5 TX · F9/F10 Engine · Ctrl+S/O Config · Ctrl+E Export");
    shortcuts->setStyleSheet(QString("color: %1; font-size: 10px;")
                                 .arg(style::textFaint().name()));
    shortcuts->setWordWrap(true);
    l->addWidget(shortcuts);

    l->addSpacing(8);

    // Close button
    auto* close_btn = new QPushButton("Close");
    close_btn->setFixedWidth(80);
    close_btn->setStyleSheet(
        "QPushButton { background: #2C2C34; color: #F2F2F7; "
        "border-radius: 4px; padding: 6px; font-size: 12px; }"
        "QPushButton:hover { background: #3A3A44; }");
    connect(close_btn, &QPushButton::clicked, dlg, &QDialog::close);
    l->addWidget(close_btn, 0, Qt::AlignRight);

    dlg->show();
}

// =========================================================================
// Hardware Audio Device Selection
// =========================================================================

// What the Automatic entry's tooltip says besides the rate: why the choice
// is shared mode (Windows) and which direction the audio system resamples.
static QString automaticRateNote(const DeviceRateChoice& choice) {
    QString note = QString::fromStdString(choice.shared_notice);
    if (!choice.resample_notice.empty() &&
        choice.shared_notice.find(choice.resample_notice) == std::string::npos) {
        if (!note.isEmpty()) note += QLatin1Char(' ');
        note += QString::fromStdString(choice.resample_notice);
    }
    return note;
}

void MainWindow::refreshDeviceRates() {
    if (!tx_panel_) return;
    if (!engine_.engineConfig().use_hw_audio) {
        tx_panel_->setAvailableSampleRates({}, false);
        return;
    }
    tx_panel_->setAvailableSampleRates(engine_.supportedSampleRates(), true);
    // The shared list is empty for devices that share no rate, and the
    // engine's rule still gives a rate then; ask the rule itself.
    const DeviceRateChoice choice = engine_.automaticDeviceRate();
    tx_panel_->setAutomaticRate(choice.rate, automaticRateNote(choice));
}

void MainWindow::refreshAutomaticRateLabel() {
    if (!tx_panel_ || !engine_.engineConfig().use_hw_audio) return;
    uint32_t stored;
    bool     automatic;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        stored    = state_.modem.sample_rate;
        automatic = state_.device_rate_automatic;
    }
    // The engine writes the resolved rate to modem.sample_rate before it
    // says so. Nothing to do while the panel already names that rate. The
    // choice is the one the engine's own build resolved and published: this
    // runs on the GUI thread for every notice, so it asks no device (a device
    // query takes a COM round trip and a context start). The query of
    // refreshDeviceRates() runs only when the device selection changes.
    if (!automatic || stored == tx_panel_->automaticRate()) return;
    DeviceRateChoice choice;
    if (!engine_.resolvedAutomaticChoice(choice)) return;
    tx_panel_->setAutomaticRate(choice.rate, automaticRateNote(choice));
}

void MainWindow::showDeviceDialog() {
    // Non-modal tool palette: keep the meters/spectrum visible while
    // choosing devices. Single instance while open; recreated per open so
    // the device list and seeded state are always current.
    if (device_dlg_) {
        device_dlg_->raise();
        device_dlg_->activateWindow();
        return;
    }
    auto* dlg = new DeviceDialog(this);
    device_dlg_ = dlg;
    dlg->setWindowFlag(Qt::Tool);
    dlg->setAttribute(Qt::WA_DeleteOnClose);
    // Seed the dialog with the engine's current audio config so it opens
    // reflecting reality and "Apply" with no change doesn't disable HW.
    {
        auto cfg = engine_.engineConfig();
        HWAudioConfig sel;
        sel.playback_device = cfg.playback_device;
        sel.capture_device  = cfg.capture_device;
        sel.playback_raw_id = cfg.playback_device_id;
        sel.playback_name   = cfg.playback_device_name;
        sel.capture_raw_id  = cfg.capture_device_id;
        sel.capture_name    = cfg.capture_device_name;
        dlg->setCurrentConfig(sel, cfg.use_hw_audio);
    }
    connect(dlg, &DeviceDialog::deviceConfigChanged,
            [this, dlg](int pb, int cap, bool hw_on) {
        // The engine opens the devices from its own enumeration, where these
        // indices may name other cards; it finds them by the identity taken
        // here from the list the user chose from. A direction left on a
        // device that is not present keeps its previous selection.
        auto cfg = engine_.engineConfig();
        cfg.use_hw_audio = hw_on;
        if (pb != DeviceDialog::kMissingDevice) {
            cfg.playback_device      = pb;
            cfg.playback_device_id   = dlg->playbackDeviceId(pb);
            cfg.playback_device_name = dlg->playbackDeviceName(pb).toStdString();
        }
        if (cap != DeviceDialog::kMissingDevice) {
            cfg.capture_device      = cap;
            cfg.capture_device_id   = dlg->captureDeviceId(cap);
            cfg.capture_device_name = dlg->captureDeviceName(cap).toStdString();
        }
        engine_.setEngineConfig(cfg);
        engine_.onConfigChanged();

        // Persist by name and backend id — enumeration indices are not
        // stable across reboots/hot-plug; restoreUiPrefs() re-resolves at
        // startup (the id tells identical devices apart).
        {
            UiSettings s;
            s.setValue("audio/hw_on", hw_on);
            s.setValue("audio/pb_name", QString::fromStdString(cfg.playback_device_name));
            s.setValue("audio/cap_name", QString::fromStdString(cfg.capture_device_name));
            s.setValue("audio/pb_id", QByteArray(
                reinterpret_cast<const char*>(cfg.playback_device_id.data()),
                static_cast<int>(cfg.playback_device_id.size())));
            s.setValue("audio/cap_id", QByteArray(
                reinterpret_cast<const char*>(cfg.capture_device_id.data()),
                static_cast<int>(cfg.capture_device_id.size())));
        }

        // Refresh the TX panel's sample-rate combo with the rates this
        // specific device pair actually supports. If HW audio is disabled
        // (loopback), revert to the standard hardcoded list.
        refreshDeviceRates();

        auto devName = [](const std::string& name) {
            return name.empty() ? QString("system default")
                                : QString::fromStdString(name);
        };
        statusBar()->showMessage(
            hw_on ? QString("Hardware audio: playback %1, capture %2")
                        .arg(devName(cfg.playback_device_name),
                             devName(cfg.capture_device_name))
                  : QString("Hardware audio: disabled (loopback)"), 3000);
    });
    dlg->show();
}

// =========================================================================
// Operate / Engineer modes + first-run welcome
// =========================================================================

void MainWindow::setOperateMode(bool on) {
    if (on == operate_mode_ && !pre_operate_state_.isEmpty() == on) {
        // Already in the requested mode with matching saved state.
        return;
    }
    // Engineering docks by objectName (makeDock sets it to the title).
    // The operating surface — central spectrum/constellation, Controls
    // (TX + alarms), Status (RX + info + link budget) — stays.
    static const char* kEngineeringDocks[] = {
        "Streams + Scope", "Diagnostics", "Tuning",
    };
    if (on) {
        // Remember the arrangement so leaving Operate mode puts the docks
        // back where the user had them — sizes and tab groupings included,
        // which setVisible(true) alone does not restore.
        pre_operate_state_ = saveState();
        for (const char* name : kEngineeringDocks) {
            if (auto* d = findChild<QDockWidget*>(QString::fromUtf8(name))) {
                d->setVisible(false);
            }
        }
    } else {
        if (!pre_operate_state_.isEmpty()) {
            restoreState(pre_operate_state_);
            pre_operate_state_.clear();
        } else {
            // No saved arrangement (mode restored from QSettings at
            // startup, or never entered this session) — just show them.
            for (const char* name : kEngineeringDocks) {
                if (auto* d = findChild<QDockWidget*>(QString::fromUtf8(name))) {
                    d->setVisible(true);
                }
            }
        }
    }
    operate_mode_ = on;
    statusBar()->showMessage(
        on ? "Operate mode — engineering panels hidden (View menu or "
             "toolbar restores the full cockpit)"
           : "Engineer mode — full cockpit", 3000);
}

void MainWindow::showWelcomeTour() {
    auto* dlg = new QDialog(this);
    dlg->setWindowTitle("Welcome to Groundwave");
    dlg->setWindowFlag(Qt::Tool);
    dlg->setAttribute(Qt::WA_DeleteOnClose);
    dlg->setMinimumWidth(520);

    auto* l = new QVBoxLayout(dlg);
    l->setContentsMargins(24, 24, 24, 18);
    l->setSpacing(10);

    auto* head = new QHBoxLayout;
    auto* icon = new QLabel;
    icon->setPixmap(QPixmap(":/icon/groundwave_32.png"));
    head->addWidget(icon);
    auto* title = new QLabel("Groundwave — digital voice, down to earth");
    title->setStyleSheet(QString("font-size: 16px; color: %1;")
                             .arg(style::textMain().name()));
    head->addWidget(title, 1);
    l->addLayout(head);

    auto* body = new QLabel(
        "<style>li { margin-bottom: 7px; }</style>"
        "<ul>"
        "<li><b>Transmit:</b> press <b>TX</b> on the Controls panel (or "
        "<b>F5</b>). The built-in loopback runs the full TX→RX chain — no "
        "hardware needed. Presets load with <b>Ctrl+1…8</b>.</li>"
        "<li><b>Tune by hand:</b> drag the blue band lines on the spectrum "
        "— the center line moves Fc, the edges set the bandwidth.</li>"
        "<li><b>Look around:</b> right-drag zooms the frequency axis, "
        "Ctrl+wheel zooms at the pointer, double-click resets.</li>"
        "<li><b>Simplify:</b> <b>Operate mode</b> (toolbar) hides the "
        "engineering panels until you want them back.</li>"
        "<li><b>Learn:</b> <b>F1</b> opens the operator guide and the "
        "RF/DSP concepts primer.</li>"
        "</ul>");
    body->setWordWrap(true);
    body->setStyleSheet(QString("color: %1; font-size: 12px;")
                            .arg(style::textMain().name()));
    l->addWidget(body);

    auto* row = new QHBoxLayout;
    auto* guide_btn = new QPushButton("Open the guide");
    auto* operate_btn = new QPushButton("Start in Operate mode");
    auto* go_btn = new QPushButton("Get started");
    go_btn->setObjectName("accentBtn");
    go_btn->setDefault(true);
    row->addWidget(guide_btn);
    row->addWidget(operate_btn);
    row->addStretch();
    row->addWidget(go_btn);
    l->addLayout(row);

    connect(guide_btn, &QPushButton::clicked, this, [this]() {
        auto* h = new HelpDialog(this);
        h->setAttribute(Qt::WA_DeleteOnClose);
        h->showTab(0);
        h->show();
    });
    connect(operate_btn, &QPushButton::clicked, dlg, [this, dlg]() {
        if (auto* op = menuBar()->findChild<QAction*>("act_operate")) {
            op->setChecked(true);
        }
        dlg->close();
    });
    connect(go_btn, &QPushButton::clicked, dlg, &QDialog::close);

    dlg->show();
}

} // namespace gw
