/**
 * @file alarm_panel.hpp
 */
#pragma once
#include "../../include/app_state.hpp"
#include "../style.hpp"
#include <QWidget>
#include <QLabel>
#include <QListWidget>
#include <QTimer>

namespace gw {

class AlarmPanel : public QWidget {
    Q_OBJECT
public:
    explicit AlarmPanel(AppState& state, QWidget* parent = nullptr);

public slots:
    void onAlarmsUpdated(gw::AlarmStatus status);

    /** Empty the alarm history in AppState AND the list widget that
     *  displays it. Public because the Alarms menu clears the log too, and
     *  a menu handler that only calls AppState::clearAlarmLog() looks like
     *  a no-op: that function does not bump alarm_log_revision, and
     *  refreshLog() short-circuits on that counter, so the stale rows stay
     *  on screen until the next genuine alarm edge. */
    void clearLog();

private slots:
    void onBlink();
    void onAcknowledge();

private:
    void buildUi();
    void setIndicator(QLabel* lbl, bool active, int severity);
    void refreshLog();

    AppState& state_;

    // Alarm indicators
    QLabel* ind_sync_;
    QLabel* ind_clip_;
    QLabel* ind_level_high_;
    QLabel* ind_snr_;
    QLabel* ind_evm_;
    QLabel* ind_ber_;
    QLabel* ind_level_low_;

    QListWidget* log_list_;
    QTimer* blink_timer_;
    bool blink_state_ = false;
    AlarmStatus last_status_;
    uint64_t last_log_revision_ = 0;  ///< change detection for refreshLog()
};

} // namespace gw
