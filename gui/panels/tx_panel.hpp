/**
 * @file tx_panel.hpp
 * @brief TX Control panel — ModCod, FEC, gain, enable
 */
#pragma once
#include "../../include/app_state.hpp"
#include "../../include/config_json.hpp"
#include "param_edit.hpp"
#include "../style.hpp"

#include <QWidget>
#include <QComboBox>
#include <QSlider>
#include <QSpinBox>
#include <QPushButton>
#include <QLabel>
#include <QCheckBox>
#include <QString>
#include <functional>
#include <string>
#include <vector>


namespace gw {

class TxPanel : public QWidget {
    Q_OBJECT
public:
    explicit TxPanel(AppState& state, QWidget* parent = nullptr);
    /** Carrier 1's layered (stereo) mode, 0 = off: applied, shown, and sent on
     *  to the engine like any other edit of the panel. */
    void setStereoMode(uint8_t mode);
    void refreshFromState();
    /** The line about a mode that is scheduled and not on the air yet. */
    void onStatsUpdated(gw::ModemStats stats);

    /** Replace the sample-rate combo entries with `rates` (the rates the
     *  selected devices share). The first entry is always "Automatic"; its
     *  label names the highest of `rates` when there is one. Falls back to
     *  the standard hardcoded list when `rates` is empty, except with
     *  `hardware` set: an empty list from hardware audio means no explicit
     *  rate can open the devices in exclusive mode, so only Automatic is
     *  offered. `hardware` is false for the software loopback. */
    void setAvailableSampleRates(const std::vector<uint32_t>& rates, bool hardware = false);

    /** Tell the panel what Automatic resolves to: `rate` is the rate the
     *  engine's rule gives for the selected devices (0 when unknown, for
     *  example in loopback), `resample_note` the sentence naming a resampled
     *  direction (empty when none). Rewrites the Automatic entry's text and
     *  tooltip only. Does not change the selection or the state, does not
     *  mark the preset modified, and emits no signal. Call it after
     *  setAvailableSampleRates(), which resets it. */
    void setAutomaticRate(uint32_t rate, const QString& resample_note);
    /** Why nothing goes out although transmit is keyed; empty when it does.
     *  The button has a third state for it, with the reason as its tip.
     *  `silent` names a carrier that sends nothing while the other does: the
     *  button reads on, and its tip adds that. */
    void setTxBlocked(const QString& reason, const QString& silent = QString());

    /** The rate the Automatic entry currently names; 0 when none. */
    uint32_t automaticRate() const { return auto_rate_hint_; }

signals:
    /** Emitted when a config change requires the engine to rebuild DSP
     *  (ModCod, FEC, FFT, sample rate — anything that changes the
     *  encoder/decoder topology). MainWindow connects this to
     *  engine.onConfigChanged() which tears down and reinitializes
     *  the whole DSP chain. */
    void configChanged();

    /** Emitted for "light" state changes that DON'T require a DSP rebuild
     *  (tx_enabled flip, tx_gain change). The engine already reads these
     *  fresh from AppState every tick, so we just refresh the dependent
     *  UI panels (InfoPanel, LinkBudgetPanel) and skip the expensive
     *  teardown/init cycle that would briefly blank the engine. */
    void uiOnlyChange();

    /** Emitted when the panel has read the state again, also after a preset
     *  or a file was loaded: an open stereo dialog follows it. */
    void carrierShown();

    /** The "Stereo…" button beside the Modulation box. */
    void stereoRequested();

    /** A widget edit was refused because it would leave the modem or OFDM
     *  parameters invalid. `reason` is the validator's sentence; the widget
     *  has gone back to the last valid value. MainWindow shows it in the
     *  status bar. */
    void editRejected(const QString& reason);

    /** An edit was applied and also moved a dependent value (Fc and BW
     *  after a sample-rate change). Shown in the status bar. */
    void editNote(const QString& note);

private slots:
    void onTxToggle();
    void onModChanged(int idx);
    void onFecChanged(int idx);
    void onFrameProfileChanged();        ///< either frame-shape field (0 = automatic)
    void onPreamblesChanged();
    void onCpChanged(int idx);
    void onFftSizeChanged(int idx);
    void onSampleRateChanged(int idx);
    void onGainChanged(int val);
    void onFreqChanged(int hz);          // QSpinBox/QSlider valueChanged(int)
    void onBandwidthChanged(int hz);
    void onCenterInBandToggled(bool on);
    void onAutoBandwidth();              ///< Snap BW to OFDM occupied bandwidth
    void onChannelPresetSelected(int idx);
    void syncChannelList();

private:
    void buildUi();
    QLabel* makeSectionLabel(const QString& text);
    QLabel* makeValueLabel(const QString& text);
    void refreshStereo();
    QPushButton* stereo_btn_    = nullptr;
    QLabel*      stereo_status_ = nullptr;  ///< the layers' rates, or "off"

    /** Refresh slider/spinbox ranges from the current sample rate so the
     *  Nyquist constraint (BW ≤ SR/2, Fc ± BW/2 within [0, SR/2]) is
     *  enforced on every config change. */
    void refreshRanges();
    /** Update the "Band: 69.0 – 96.0 kHz" readout from current Fc and BW. */
    void refreshBandLabel();

    /** Apply `mutate` to AppState under the lock, then check the resulting
     *  ofdm/frame/modem with paramEditProblem(). On a problem the three
     *  structs are put back, editRejected() is emitted, and false is
     *  returned (the caller refreshes the widgets). */
    bool applyEdit(const char* what, const std::function<void(AppState&)>& mutate);

    AppState& state_;

    QString      tx_blocked_;   ///< see setTxBlocked()
    QString      tx_silent_;    ///< see setTxBlocked()
    QString      tx_btn_tip_;
    void         showTxButton(bool on);

    QPushButton* tx_btn_;
    QComboBox*   mod_combo_;
    QComboBox*   fec_combo_;
    QSpinBox*    long_syms_spin_ = nullptr;  // pinned long preamble bodies, 0 = automatic
    QComboBox*   preambles_combo_ = nullptr; // FrameParams::preambles
    QLabel*      change_label_   = nullptr;  // a scheduled change of mode; hidden when there is none
    QLabel*      profile_label_  = nullptr;  // the derived count, or why a pin is refused
    QComboBox*   cp_combo_;
    QComboBox*   fft_combo_;
    QComboBox*   sr_combo_;
    /// What the Automatic entry names, as last reported to
    /// setAutomaticRate() (or, until then, the top of the list given to
    /// setAvailableSampleRates()); 0 when unknown.
    uint32_t     auto_rate_hint_ = 0;
    /// The list given to setAvailableSampleRates(), and whether it is a
    /// device's (false: software loopback, any rate).
    std::vector<uint32_t> device_rates_;
    bool         hardware_rates_ = false;
    /// The entry of the channel list in force; a refused one goes back to it.
    int          channel_applied_ = 0;
    bool         channel_index_moved_ = false;
    /// The resampled-direction sentence shown in the Automatic entry's tooltip.
    QString      auto_rate_note_;
    QSlider*     gain_slider_;
    QLabel*      gain_label_;

    // Center frequency (Hz): slider (coarse) + spinbox (precise) — both
    // bounded by the current Nyquist frequency.
    QSlider*     freq_slider_;
    QSpinBox*    freq_spin_;
    QLabel*      freq_label_;

    // Signal bandwidth (Hz): same dual control, capped at SR/2.
    QSlider*     bw_slider_;
    QSpinBox*    bw_spin_;

    // Live-computed band edge readout, e.g. "69.0 – 96.0 kHz"
    QLabel*      band_label_;

    // When on, dragging BW keeps Fc such that the upper edge stays inside
    // Nyquist and the lower edge stays ≥ 0.
    QCheckBox*   center_in_band_;

    // SCA / channel slot picker — pre-defined frequency plans optimized for
    // FM-broadcast subcarriers (67 kHz, 92 kHz) plus user-named slots.
    QComboBox*   channel_preset_;

    QLabel*      preset_label_;

    bool         updating_ = false;  // re-entrancy guard during refresh
};

} // namespace gw
