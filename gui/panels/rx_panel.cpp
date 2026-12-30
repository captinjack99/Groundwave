/**
 * @file rx_panel.cpp
 */
#include "rx_panel.hpp"
#include "rx_status.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QFrame>
#include <QSignalBlocker>
#include <QStyle>
#include <cmath>
#include <mutex>
#include <string>

namespace gw {

RxPanel::RxPanel(AppState& state, QWidget* parent)
    : QWidget(parent), state_(state)
{
    buildUi();
}

QLabel* RxPanel::makeBigValue(const QString& text) {
    auto* l = new QLabel(text);
    l->setObjectName("bigValue");
    l->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    return l;
}

void RxPanel::buildUi() {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING);
    root->setSpacing(style::dim::ITEM_SPACING);

    auto addSep = [&]() {
        auto* line = new QFrame;
        line->setFrameShape(QFrame::HLine);
        line->setStyleSheet("background: #1C1C28; max-height: 1px; border: none;");
        root->addSpacing(4);
        root->addWidget(line);
        root->addSpacing(2);
    };

    auto addSection = [&](const QString& title) {
        auto* l = new QLabel(title.toUpper());
        l->setObjectName("sectionTitle");
        root->addWidget(l);
    };

    auto addMetric = [&](const QString& label, QLabel** out, bool big = false) {
        auto* row = new QHBoxLayout;
        row->setSpacing(8);
        auto* lbl = new QLabel(label);
        lbl->setMinimumWidth(80);
        row->addWidget(lbl, 0);
        *out = big ? makeBigValue("—") : new QLabel("—");
        if (!big) {
            (*out)->setObjectName("valueLabel");
            (*out)->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        }
        row->addWidget(*out, 1);
        root->addLayout(row);
    };

    // ---- Sync ----
    addSection("Synchronization");
    {
        auto* row = new QHBoxLayout;
        sync_indicator_ = new QLabel("●");
        sync_indicator_->setFixedWidth(16);
        sync_indicator_->setAlignment(Qt::AlignCenter);
        sync_label_ = new QLabel("Searching...");
        sync_label_->setObjectName("valueLabel");
        sync_label_->setWordWrap(true);
        row->addWidget(sync_indicator_);
        row->addWidget(sync_label_, 1);
        root->addLayout(row);
    }
    change_label_ = new QLabel;
    change_label_->setObjectName("mode_change_line");
    change_label_->setWordWrap(true);
    change_label_->setVisible(false);
    root->addWidget(change_label_);

    // ---- Station ----
    addSep();
    addSection("Station");
    // Plain text throughout: the names come from the air.
    station_name_ = new QLabel;
    station_name_->setObjectName("rxStationName");
    station_name_->setTextFormat(Qt::PlainText);
    station_name_->setWordWrap(true);
    root->addWidget(station_name_);
    for (size_t i = 0; i < rx_streams_.size(); ++i) {
        RxStreamRow& r = rx_streams_[i];
        r.play = new QCheckBox;
        r.play->setObjectName(QString("rxStream%1").arg(i));
        r.play->setToolTip("Play this stream. A stream that is off stays off, whatever the "
                           "station announces.");
        r.about = new QLabel;
        r.about->setObjectName(QString("rxStreamAbout%1").arg(i));
        r.about->setTextFormat(Qt::PlainText);
        r.about->setWordWrap(true);
        r.about->setContentsMargins(20, 0, 0, 0);
        connect(r.play, &QCheckBox::toggled, this, [this, i](bool on) {
            std::lock_guard<std::mutex> lk(state_.mtx);
            const uint32_t bit = 1u << i;
            state_.rx_streams_off = on ? state_.rx_streams_off & ~bit : state_.rx_streams_off | bit;
        });
        root->addWidget(r.play);
        root->addWidget(r.about);
    }
    refreshStation();

    // ---- Signal Quality ----
    addSep();
    addSection("Signal Quality");
    addMetric("SNR",  &snr_value_,  true);
    addMetric("EVM",  &evm_value_,  false);
    addMetric("MER",  &mer_value_,  false);
    // Same name and same quantity as the Tuning panel's CFO readout —
    // these two used to show DIFFERENT values ("Δf" = fractional-only
    // here, "CFO" = integer+fractional there) under different names.
    addMetric("CFO",  &freq_offset_value_, false);
    freq_offset_value_->setToolTip(
        "Total carrier frequency offset (integer + fractional) as "
        "corrected by the receiver. Matches the Tuning panel's CFO.");

    // ---- Frame Counters ----
    addSep();
    addSection("Frames");
    addMetric("TX",   &frames_tx_);
    addMetric("RX",   &frames_rx_);
    addMetric("OK",   &frames_ok_);
    addMetric("ERR",  &frames_err_);
    // This is the post-FEC FRAME error rate (frames_bad / frames_rx),
    // not a bit error rate — labeling it "BER" misled by orders of
    // magnitude.
    addMetric("FER",  &ber_value_);
    ber_value_->setToolTip(
        "Post-FEC frame error rate over the last 128 frames since the "
        "receiver last acquired (the window restarts at every acquisition). "
        "The cumulative counts are OK / ERR above. Not a bit error rate.");

    // ---- AGC ----
    addSep();
    addSection("AGC");
    addMetric("Gain", &agc_value_);

    root->addStretch();
}

void RxPanel::setStatus(QLabel* lbl, const char* status) {
    // The status travels in the dynamic property "status", NOT in the
    // objectName. The size and font of these readouts live on their ids
    // (#bigValue 22 px mono, #valueLabel 13 px mono); renaming the label to
    // statusGood/Warn/Error used to drop those rules on the first stats
    // tick, collapsing the SNR hero readout to the 11 px proportional base
    // font for the rest of the session.
    if (lbl->property("status").toString() == QLatin1String(status)) return;
    lbl->setProperty("status", QString::fromLatin1(status));
    // Re-resolve the stylesheet only when the state actually changed: an
    // unpolish/polish per label per 30 Hz tick is measurable work for
    // nothing.
    lbl->style()->unpolish(lbl);
    lbl->style()->polish(lbl);
}

void RxPanel::applyStatusColor(QLabel* lbl, float value, float good, float warn_thresh) {
    if (value >= good)             setStatus(lbl, "good");
    else if (value >= warn_thresh) setStatus(lbl, "warn");
    else                           setStatus(lbl, "error");
}

void RxPanel::refreshStation() {
    std::array<AppState::ServiceHeard, 2> heard;
    std::array<StreamImage, MAX_STREAMS> audio;
    uint32_t off = 0;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        heard = state_.service_heard;
        audio = state_.stream_audio;
        off   = state_.rx_streams_off;
    }
    // One station may send on both carriers, each with its own streams.
    std::string name;
    for (const auto& h : heard)
        if (name.empty()) name = h.station.station;
    const bool any = heard[0].heard || heard[1].heard;
    station_name_->setText(!name.empty() ? QString::fromStdString(name)
                           : any         ? QStringLiteral("no name")
                                         : QStringLiteral("—"));
    for (size_t i = 0; i < rx_streams_.size(); ++i) {
        const ServiceStream* s = nullptr;
        for (const auto& h : heard)
            if (!s) s = h.station.stream(static_cast<uint8_t>(i));
        const bool is_off = ((off >> i) & 1u) != 0;
        const std::string arrives = streamHeardText(audio[i]);
        RxStreamRow& r = rx_streams_[i];
        const bool show = s || is_off || !arrives.empty();
        r.play->setVisible(show);
        r.about->setVisible(show);
        if (!show) continue;
        QString text = s && !s->name.empty() ? QString::fromStdString(s->name)
                                             : QString("Stream %1").arg(i);
        text.replace('&', "&&");   // a single one would mark a shortcut key
        r.play->setText(text);
        const QSignalBlocker quiet(r.play);
        r.play->setChecked(!is_off);
        r.about->setText(s ? QString::fromStdString(serviceStreamText(*s))
                           : arrives.empty() ? QStringLiteral("not announced")
                                             : QString::fromStdString(arrives));
    }
}

void RxPanel::onStatsUpdated(gw::ModemStats stats) {
    refreshStation();
    // Status line
    sync_label_->setText(QString::fromStdString(rxStatusText(stats)));
    sync_indicator_->setText("●");
    const QColor sync_c = stats.rx_status == RxStatus::Receiving ? style::textOk()
                        : stats.rx_status == RxStatus::TooWeak   ? style::textError()
                                                                 : style::textWarn();
    sync_indicator_->setStyleSheet(QString("color: %1;").arg(sync_c.name()));

    // A mode change the station announced: text only.
    std::string coming;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        const CarrierReadout& c2 = state_.engine_status.carrier2;
        coming = modeChangeLines(stats, c2.enabled ? &c2.stats : nullptr);
    }
    change_label_->setText(QString::fromStdString(coming));
    change_label_->setVisible(!coming.empty());

    // A figure that is not there (NaN) is a dash, in no color.
    const auto dash = [this](QLabel* lbl) {
        lbl->setText(QStringLiteral("—"));
        setStatus(lbl, "");
    };

    // SNR (big readout)
    if (std::isfinite(stats.snr_db)) {
        snr_value_->setText(QString("%1 dB").arg(stats.snr_db, 0, 'f', 1));
        applyStatusColor(snr_value_, stats.snr_db,
                         state_.alarm_thresh.snr_low_db + 6.f,
                         state_.alarm_thresh.snr_low_db);
    } else {
        dash(snr_value_);
    }

    // EVM and MER
    if (std::isfinite(stats.evm_percent)) {
        evm_value_->setText(QString("%1 %").arg(stats.evm_percent, 0, 'f', 2));
        applyStatusColor(evm_value_,
                         state_.alarm_thresh.evm_high_pct - stats.evm_percent,
                         10.f, 0.f);
        const float mer = (stats.evm_percent > 0.01f)
            ? -20.f * std::log10(stats.evm_percent / 100.f)
            : 60.f;
        mer_value_->setText(QString("%1 dB").arg(mer, 0, 'f', 2));
        setStatus(mer_value_, mer > 25.f ? "good" : mer > 12.f ? "warn" : "error");
    } else {
        dash(evm_value_);
        dash(mer_value_);
    }

    // Carrier frequency offset being corrected (preamble derotation plus
    // the PLL residual), matching the Tuning panel's CFO readout.
    freq_offset_value_->setText(std::isfinite(stats.cfo_total_hz)
        ? QString("%1 Hz").arg(stats.cfo_total_hz, 0, 'f', 1)
        : QStringLiteral("—"));

    // Counters
    frames_tx_->setText(QString::number(static_cast<long long>(stats.frames_tx)));
    frames_rx_->setText(QString::number(static_cast<long long>(stats.frames_rx)));
    frames_ok_->setText(QString::number(static_cast<long long>(stats.frames_ok)));

    frames_err_->setText(QString::number(static_cast<long long>(stats.frames_bad)));
    setStatus(frames_err_, stats.frames_bad == 0 ? "good" : "error");

    // FER (post-FEC frame error rate)
    if (!std::isfinite(stats.ber_estimate))
        ber_value_->setText(QStringLiteral("—"));
    else if (stats.ber_estimate < 1e-9f)
        ber_value_->setText("< 1e-9");
    else
        ber_value_->setText(QString("%1").arg(stats.ber_estimate, 0, 'e', 2));
}

void RxPanel::onAgcUpdated(float gain_db) {
    // NaN: the input is an IQ recording, which bypasses the receiver's AGC.
    agc_value_->setText(std::isfinite(gain_db)
        ? QString("%1 dB").arg(gain_db, 0, 'f', 1)
        : QString("bypassed (IQ file)"));
}

} // namespace gw
