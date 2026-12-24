/**
 * @file info_panel.hpp
 * @brief Computed parameters panel — bit rates, subcarrier counts, SNR margin
 */
#pragma once
#include "../../include/app_state.hpp"
#include "../style.hpp"
#include <QWidget>
#include <QLabel>

namespace gw {

class InfoPanel : public QWidget {
    Q_OBJECT
public:
    explicit InfoPanel(AppState& state, QWidget* parent = nullptr);

public slots:
    /** Full refresh: computed parameters (after a config change), then
     *  refreshLive(). */
    void refresh();
    /** Live part only — hierarchical-layer status and the engine's own
     *  report (EngineStatus). Cheap; connected to every stats tick. */
    void refreshLive();

private:
    void buildUi();
    void refreshEngine(const EngineStatus& es);
    void refreshCarrier2(const CarrierReadout& c2);
    QLabel* addRow(QLayout* layout, const QString& field);

    AppState& state_;

    QLabel* sub_spacing_;
    QLabel* sym_duration_;
    QLabel* active_sc_;
    QLabel* data_sc_;
    QLabel* pilot_sc_;
    QLabel* gross_br_;
    QLabel* fec_br_;     ///< after repeats and the inner code
    QLabel* net_br_;     ///< the link's net rate (carrierLinkRate)
    QLabel* throughput_title_;
    QLabel* spec_eff_;
    QLabel* sig_bw_;
    QLabel* configured_bw_;   ///< modem.signal_bw (allocation bandwidth target)
    QLabel* overheads_;       ///< CP, pilots, and the parts from gross to net

    // Hierarchical-modulation layer status. The whole block is hidden when
    // the engine isn't running in hierarchical mode (hier_active == false
    // in ModemStats); when active, it shows HP and LP frame counters and
    // a colored badge summarizing graceful-degradation state.
    QLabel* hier_section_title_;
    QLabel* hier_badge_;       // colored status: stereo / mono / lost
    QLabel* hp_status_;
    QLabel* lp_status_;
    QLabel* hp_frames_;
    QLabel* lp_frames_;
    int     hier_badge_state_ = -1;   ///< last badge drawn, -1 = none yet

    // Engine report (EngineStatus): what the running engine built, which
    // can differ from what was configured.
    QLabel* eng_outer_        = nullptr;  ///< RS codewords / parity, or off
    QLabel* eng_payload_      = nullptr;  ///< audio bytes / LDPC payload bytes
    QLabel* eng_decoder_      = nullptr;  ///< BP / ORBGRAND (+ refusal note)
    QLabel* eng_hier_         = nullptr;  ///< hierarchy as built (+ note)
    QLabel* eng_filters_      = nullptr;  ///< converter taps, over-budget flag
    QLabel* eng_queue_        = nullptr;  ///< TX lead, short writes
    QLabel* eng_xruns_        = nullptr;  ///< capture / playback xruns, resyncs
    QLabel* eng_protect_      = nullptr;  ///< per-stream Opus protection
    QLabel* eng_notice_title_ = nullptr;
    QLabel* eng_notice_       = nullptr;  ///< last engine notice (persistent)

    // Carrier 2 (EngineStatus::carrier2). The whole block is hidden unless
    // carrier 2 is enabled, so a single-carrier panel is unchanged.
    QWidget* c2_box_      = nullptr;
    QLabel*  c2_state_    = nullptr;
    QLabel*  c2_note_     = nullptr;
    QLabel*  c2_mode_     = nullptr;
    QLabel*  c2_streams_  = nullptr;
    QLabel*  c2_shape_    = nullptr;
    QLabel*  c2_sync_     = nullptr;
    QLabel*  eng_change_  = nullptr;   ///< an announced mode change, as on the RX panel
    QLabel*  c2_snr_      = nullptr;
    QLabel*  c2_fer_      = nullptr;
    QLabel*  c2_frames_   = nullptr;
    QLabel*  c2_level_    = nullptr;
    QLabel*  c2_payload_  = nullptr;
};

} // namespace gw
