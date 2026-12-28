/**
 * @file rx_panel.hpp
 */
#pragma once
#include "../../include/app_state.hpp"
#include "../style.hpp"
#include <QWidget>
#include <QCheckBox>
#include <QLabel>
#include <array>

namespace gw {

class RxPanel : public QWidget {
    Q_OBJECT
public:
    explicit RxPanel(AppState& state, QWidget* parent = nullptr);

public slots:
    void onStatsUpdated(gw::ModemStats stats);
    void onAgcUpdated(float gain_db);

private:
    void buildUi();
    void applyStatusColor(QLabel* lbl, float value, float good, float warn);
    /** Set the "status" dynamic property (good / warn / error) that the
     *  stylesheet colors by, keeping the label's own id and so its size
     *  and font. Repolishes only when the state changes. */
    void setStatus(QLabel* lbl, const char* status);
    QLabel* makeBigValue(const QString& text);
    QLabel* makeFieldRow(QWidget* parent, QLayout* layout,
                         const QString& label, QLabel** value_out);

    /** The station heard and its streams, from AppState::service_heard. */
    void refreshStation();

    AppState& state_;

    // Station
    struct RxStreamRow {
        QCheckBox* play  = nullptr;   ///< off: received, not played
        QLabel*    about = nullptr;
    };
    QLabel* station_name_;
    std::array<RxStreamRow, kServiceMaxStreams> rx_streams_;

    // Sync
    QLabel* sync_indicator_;
    QLabel* sync_label_;
    QLabel* change_label_;     ///< an announced mode change; hidden when there is none

    // Key measurements — large display
    QLabel* snr_value_;
    QLabel* evm_value_;
    QLabel* mer_value_;
    QLabel* freq_offset_value_;

    // Frames
    QLabel* frames_tx_;
    QLabel* frames_rx_;
    QLabel* frames_ok_;
    QLabel* frames_err_;
    QLabel* ber_value_;

    // AGC
    QLabel* agc_value_;
};

} // namespace gw
