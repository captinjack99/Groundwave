/**
 * @file main_window.hpp
 * @brief Groundwave main window — QMainWindow + QDockWidget layout
 *
 * Layout:
 *   Central:    SpectrumWidget (full width, top 60%) + ConstellationWidget (bottom-right)
 *   Left dock:  TxPanel (top) + AlarmPanel (bottom)
 *   Right dock: RxPanel (top) + InfoPanel (bottom)
 *   Bottom dock: MeterWidget
 */
#pragma once
#include "../include/app_state.hpp"
#include "data_bridge.hpp"
#include "audio_engine.hpp"
#include "style.hpp"

#include <QMainWindow>
#include <QDockWidget>
#include <QElapsedTimer>
#include <QLabel>
#include <QPointer>
#include <QByteArray>
#include <functional>

namespace gw {

// Forward declarations
class SpectrumWidget;
class ConstellationWidget;
class MeterWidget;
class TxPanel;
class RxPanel;
class AlarmPanel;
class InfoPanel;
class StreamPanel;
class ScopeWidget;
class LinkBudgetPanel;
class TuningPanel;
class ChannelResponseWidget;
class EyeDiagramWidget;
class PLSStatusWidget;
class DeviceDialog;
class HierarchicalDialog;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(AppState& state, QWidget* parent = nullptr);

    DataBridge& bridge() { return bridge_; }

    /** Write the configuration to `path`, or read it from there, as Save and
     *  Load do after their file dialogs. The disk is used with the state lock
     *  free. */
    bool saveConfigTo(const QString& path);
    bool loadConfigFrom(const QString& path);
    /** TEST SEAM. Called right before the disk is used by the two above. */
    std::function<void()> test_before_disk_;

protected:
    void closeEvent(QCloseEvent* e) override;

private:
    void buildLayout();
    void buildMenuBar();
    void buildStatusBar();
    void buildKeyboardShortcuts();

    // What a keyed transmitter is doing: announceTx() after the key is
    // pressed, watchTx() a few times a second.
    enum class TxSaid { Nothing, Quiet, Sending, Blocked, Off };
    void announceTx();
    void watchTx();
    TxSaid        tx_said_ = TxSaid::Off;
    QString       tx_why_;
    uint64_t      tx_frames_seen_ = 0;
    QElapsedTimer tx_progress_;
    bool    tx_refused_ = false;   ///< a refusal or a stop was seen at the last look
    QString link_refusal_seen_;    ///< the engine's, as the readouts last had it
    void exportSpectrumPNG();
    void showAboutDialog();
    void showDeviceDialog();
    /// Save/Load config via file dialog — shared by the File menu and the
    /// Ctrl+S / Ctrl+O shortcuts so the locking + post-load refresh logic
    /// can't drift apart again (the shortcut copies used to skip the state
    /// lock AND the panel refreshes).
    void saveConfigInteractive();
    void loadConfigInteractive();
    /** UI preference persistence (QSettings "Groundwave/MainWindow"):
     *  engine-menu toggles and view options (theme, mask, EVM detail,
     *  colormap, peak hold, averaging, auto-range, dB range). Restore
     *  runs at the end of the ctor by toggling the named menu actions so
     *  the engine config and widget state stay in sync with the checks;
     *  save runs from closeEvent. */
    void restoreUiPrefs();
    void saveUiPrefs();

    /** Session persistence (the whole AppState as JSON, config_json.hpp
     *  saveSessionState / loadSessionState). Load runs once at the end of
     *  the ctor, before the engine starts; save runs from closeEvent.
     *  The file is session.json under QStandardPaths::AppConfigLocation, or
     *  beside the QSettings store when the application has moved that store
     *  out of the platform default (the GUI walker does). Neither call ever
     *  blocks with a dialog, and a load never leaves transmit on. */
    QString sessionFilePath() const;
    void loadSessionAtStart();
    void saveSessionAtExit();
    /** Set when a session file was refused and could not be moved aside:
     *  exit then leaves it alone rather than overwrite what the user may
     *  want to recover. */
    bool session_save_blocked_ = false;

    /** Check that preset `slot` would leave valid modem/OFDM parameters
     *  (validateParams on copies). On a problem `why` holds the sentence and
     *  nothing is applied. Call with state_.mtx held. */
    bool presetUsable(int slot, QString& why) const;
    /** Apply the dark or light palette: swap the application stylesheet and
     *  move the runtime theme token the custom-painted instruments read,
     *  then repaint everything (a stylesheet change alone never reaches a
     *  widget that draws its own face). */
    void applyTheme(bool light);
    /** Re-read active_preset_slot / presets[] under the state lock and
     *  update the status-bar preset label. The single sink for every path
     *  that applies, saves or renames a preset. */
    void refreshPresetLabel();
    /// Give the TX panel the device pair's shared rates and what Automatic
    /// resolves to for it (the engine's rule, also for pairs that share no
    /// rate). Loopback: the panel's standard list and no resolved rate.
    void refreshDeviceRates();
    /// The engine rewrote modem.sample_rate or the devices changed: update
    /// the Automatic entry's text if the rule now gives another rate. Reads
    /// and displays only; touches neither the selection nor the state.
    void refreshAutomaticRateLabel();
    /** Apply the theme to the status-bar labels, whose colours are set with
     *  per-widget stylesheets and so are out of the application sheet's
     *  reach. The dynamic ones (sync / tick / engine) re-colour themselves
     *  on the next stats tick. */
    void restyleStatusBar();
    /** Enable/annotate the "Constellation EVM-detail mode" action for the
     *  current modulation: the per-point nearest-reference classification
     *  is only affordable up to 64 constellation points. */
    void refreshEvmDetailAction();
    /** Audio-monitor health LED: 0 = not reported by the engine (grey),
     *  1 = running (green), 2 = failed to start (red). It starts at 0 and
     *  stays there until the engine reports — a green dot the GUI has not
     *  observed would be a lie exactly where the user goes to diagnose
     *  silence. */
    void setAudioMonitorIndicator(int state);
    int  audio_monitor_state_ = 0;

public:
    /** Open the hierarchical-modulation configuration dialog. Public
     *  because the TX panel invokes it from its inline "Hier" button.
     *  After accept, writes the new config to both `engine_` (live
     *  effect) and `state_.hier` (so panels can read it). */
    void openHierarchicalDialog();

private:
    QDockWidget* makeDock(const QString& title, QWidget* widget,
                           Qt::DockWidgetArea area, int min_w = 200);

    // State & bridge
    AppState&    state_;
    DataBridge   bridge_;
    AudioEngine  engine_;

    // Widgets
    SpectrumWidget*       spectrum_widget_      = nullptr;
    ConstellationWidget*  constellation_widget_ = nullptr;
    MeterWidget*          meter_widget_         = nullptr;
    TxPanel*              tx_panel_             = nullptr;
    RxPanel*              rx_panel_             = nullptr;
    AlarmPanel*           alarm_panel_          = nullptr;
    InfoPanel*            info_panel_           = nullptr;
    StreamPanel*          stream_panel_         = nullptr;
    ScopeWidget*          scope_widget_         = nullptr;
    LinkBudgetPanel*      link_budget_panel_    = nullptr;
    TuningPanel*          tuning_panel_         = nullptr;
    ChannelResponseWidget* channel_widget_      = nullptr;
    EyeDiagramWidget*     eye_widget_           = nullptr;
    PLSStatusWidget*      pls_widget_           = nullptr;

    // Status bar labels
    QLabel* status_sync_   = nullptr;
    QLabel* status_snr_    = nullptr;
    QLabel* status_preset_ = nullptr;
    QLabel* status_tick_   = nullptr;   // engine tick latency max/avg
    QLabel* status_engine_ = nullptr;   // engine running/stopped + frame counter
    QLabel* status_audio_  = nullptr;   // audio_monitor health (tri-state)

    // Non-modal configuration palettes. Single instance while open
    // (re-open raises), recreated on each open so they always seed from
    // the current engine/app state. QPointer nulls itself on close
    // (WA_DeleteOnClose).
    QPointer<DeviceDialog>       device_dlg_;
    QPointer<HierarchicalDialog> hier_dlg_;

    /** Operate mode: progressive disclosure. ON hides the three
     *  engineering docks — "Tuning", "Streams + Scope" and
     *  "Diagnostics" — and leaves the operating surface: the central
     *  spectrum and constellation, the "Controls" dock (TX + alarms) and
     *  the "Status" dock (RX, info, link budget). Link Budget, Info and
     *  Alarms live inside those two docks and deliberately stay visible.
     *  The dock arrangement is saved on entry and restored on exit; the
     *  mode itself persists across sessions. */
    void setOperateMode(bool on);
    bool operate_mode_ = false;

    /** First-run welcome card (also Help → Welcome). */
    void showWelcomeTour();

    /** Dock/toolbar arrangement as buildLayout() left it, captured at the
     *  end of the constructor before any saved state is restored. View →
     *  Reset Layout restores this. */
    QByteArray default_dock_state_;
    /** Dock arrangement as it was when Operate mode was entered, so leaving
     *  the mode puts the engineering docks back where the user had them
     *  rather than where they happened to default. Empty while Operate mode
     *  is off. */
    QByteArray pre_operate_state_;
};

} // namespace gw
