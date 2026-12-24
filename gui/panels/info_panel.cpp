/**
 * @file info_panel.cpp
 */
#include "info_panel.hpp"
#include "rx_status.hpp"
#include "../../include/link_rate.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QFrame>
#include <QStringList>
#include "../../include/link_modes.hpp"
#include "../../include/snr_calculator.hpp"
#include <cmath>

namespace gw {

static QString fmtBitrate(float bps) {
    if (bps >= 1e6f) return QString("%1 Mbps").arg(bps / 1e6f, 0, 'f', 2);
    if (bps >= 1e3f) return QString("%1 kbps").arg(bps / 1e3f, 0, 'f', 1);
    return QString("%1 bps").arg(bps, 0, 'f', 0);
}

InfoPanel::InfoPanel(AppState& state, QWidget* parent)
    : QWidget(parent), state_(state)
{
    buildUi();
    refresh();
}

QLabel* InfoPanel::addRow(QLayout* layout, const QString& field) {
    auto* row  = new QHBoxLayout;
    row->setSpacing(8);
    auto* lbl  = new QLabel(field);
    lbl->setMinimumWidth(120);
    auto* val  = new QLabel("—");
    val->setObjectName("valueLabel");
    val->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    row->addWidget(lbl);
    row->addWidget(val, 1);
    static_cast<QVBoxLayout*>(layout)->addLayout(row);
    return val;
}

void InfoPanel::buildUi() {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING);
    root->setSpacing(style::dim::ITEM_SPACING);

    auto sec = [&](const QString& t) {
        auto* l = new QLabel(t.toUpper());
        l->setObjectName("sectionTitle");
        root->addWidget(l);
    };
    auto sep = [&]() {
        auto* f = new QFrame;
        f->setFrameShape(QFrame::HLine);
        f->setStyleSheet("background:#1C1C28;max-height:1px;border:none;");
        root->addSpacing(4); root->addWidget(f); root->addSpacing(2);
    };

    sec("OFDM");
    sub_spacing_  = addRow(root, "Subcarrier spacing");
    sym_duration_ = addRow(root, "Symbol duration");
    active_sc_    = addRow(root, "Active subcarriers");
    data_sc_      = addRow(root, "Data subcarriers");
    pilot_sc_     = addRow(root, "Pilot subcarriers");

    sep();
    throughput_title_ = new QLabel("THROUGHPUT");
    throughput_title_->setObjectName("sectionTitle");
    root->addWidget(throughput_title_);
    gross_br_      = addRow(root, "Gross  (raw OFDM)");
    fec_br_        = addRow(root, "After FEC");
    net_br_        = addRow(root, "Net");
    spec_eff_      = addRow(root, "Spectral eff.");
    sig_bw_        = addRow(root, "OFDM-occupied BW");
    // signal_bw is the allocation's bandwidth TARGET (the guards widen so
    // the active carriers fit inside it); it no longer sets any filter —
    // the converter filters are planned from the occupied carriers.
    configured_bw_ = addRow(root, "Configured BW (target)");
    overheads_     = addRow(root, "Overheads");
    overheads_->setStyleSheet("color:#8E8E93; font-size:10px;");
    overheads_->setWordWrap(true);
    gross_br_->setObjectName("info_gross_rate");
    fec_br_->setObjectName("info_coded_rate");
    net_br_->setObjectName("info_net_rate");
    spec_eff_->setObjectName("info_spec_eff");
    overheads_->setObjectName("info_overheads");

    // Link Budget section removed — its hardcoded SNR table didn't track
    // FEC rate / CP / FFT changes and shadowed the proper LinkBudgetPanel
    // below it. The dedicated LinkBudgetPanel now owns this readout.

    // ---- Hierarchical modulation layer status ----
    sep();
    hier_section_title_ = new QLabel("HIERARCHICAL LAYERS");
    hier_section_title_->setObjectName("sectionTitle");
    root->addWidget(hier_section_title_);

    hier_badge_ = new QLabel("—");
    hier_badge_->setAlignment(Qt::AlignCenter);
    hier_badge_->setStyleSheet(
        "QLabel { padding:6px; border-radius:4px; background:#2C2C36; "
        "color:#8E8E93; font-weight:bold; }");
    hier_badge_->setToolTip(
        "Graceful-degradation status. STEREO = HP and LP both decoded; "
        "MONO FALLBACK = HP locked but LP failed (stream 1 dropped); "
        "LOSS = HP also failed.");
    root->addWidget(hier_badge_);

    hp_status_   = addRow(root, "HP (Mid) layer");
    lp_status_   = addRow(root, "LP (Side) layer");
    hp_frames_   = addRow(root, "HP frames OK/bad");
    lp_frames_   = addRow(root, "LP frames OK/bad");

    // ---- What the running engine actually does ----
    // Configuration says what was asked for; these rows say what the engine
    // built from it (EngineStatus), because the two can differ: ORBGRAND is
    // refused where its query budget cannot cover the code, a hierarchical
    // split can be reconciled or refused, Opus protection depends on the
    // stream's content type, and a missing device leaves the engine in
    // loopback.
    sep();
    sec("Engine");
    eng_change_   = addRow(root, "Coming mode change");
    eng_change_->setObjectName("mode_change_info");
    eng_outer_    = addRow(root, "Outer code");
    eng_payload_  = addRow(root, "Frame payload");
    eng_decoder_  = addRow(root, "Inner decoder");
    eng_hier_     = addRow(root, "Hierarchy");
    eng_filters_  = addRow(root, "Converter filters");
    eng_queue_    = addRow(root, "TX queue");
    eng_xruns_    = addRow(root, "Device xruns");
    eng_protect_  = addRow(root, "Audio protection");
    eng_protect_->setWordWrap(true);
    eng_notice_title_ = new QLabel("Last engine notice");
    root->addWidget(eng_notice_title_);
    eng_notice_ = new QLabel("—");
    eng_notice_->setObjectName("valueLabel");
    eng_notice_->setWordWrap(true);
    eng_notice_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    root->addWidget(eng_notice_);

    // ---- Carrier 2 (hidden unless enabled) ----
    c2_box_ = new QWidget;
    auto* c2 = new QVBoxLayout(c2_box_);
    c2->setContentsMargins(0, 0, 0, 0);
    c2->setSpacing(style::dim::ITEM_SPACING);
    {
        auto* f = new QFrame;
        f->setFrameShape(QFrame::HLine);
        f->setStyleSheet("background:#1C1C28;max-height:1px;border:none;");
        c2->addSpacing(4); c2->addWidget(f); c2->addSpacing(2);
        auto* l = new QLabel(QString("Carrier 2").toUpper());
        l->setObjectName("sectionTitle");
        c2->addWidget(l);
    }
    c2_state_   = addRow(c2, "State");
    c2_mode_    = addRow(c2, "Link mode");
    c2_streams_ = addRow(c2, "Streams");
    c2_shape_   = addRow(c2, "Preamble");
    c2_shape_->setToolTip(
        "Carrier 2's preamble long symbols, read only. "
        "Carrier 2 has no editor: change them with the carrier's "
        "\"frame_profile\" entry in the configuration file, then load the "
        "file. Both ends of a link must carry the same value.");
    c2_sync_    = addRow(c2, "Sync");
    c2_snr_     = addRow(c2, "SNR");
    c2_fer_     = addRow(c2, "FER");
    c2_frames_  = addRow(c2, "Frames OK/bad");
    c2_level_   = addRow(c2, "Level");
    c2_payload_ = addRow(c2, "Frame payload");
    c2_note_ = new QLabel("—");
    c2_note_->setObjectName("valueLabel");
    c2_note_->setWordWrap(true);
    c2_note_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    c2->addWidget(new QLabel("Restriction in force"));
    c2->addWidget(c2_note_);
    c2_box_->setVisible(false);
    root->addWidget(c2_box_);

    root->addStretch();
}

void InfoPanel::refresh() {
    ComputedParams cp;
    LinkRateInputs in;
    float configured_bw_hz = 0.f;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        cp          = state_.computedParams();
        in          = linkRateInputs(state_);
        configured_bw_hz = state_.modem.signal_bw;
    }

    sub_spacing_->setText(QString("%1 Hz")
        .arg(cp.subcarrier_spacing_hz, 0, 'f', 1));
    sym_duration_->setText(QString("%1 ms")
        .arg(cp.symbol_duration_ms, 0, 'f', 2));
    active_sc_->setText(QString::number(cp.active_subcarriers));
    data_sc_->setText(QString::number(cp.data_subcarriers));
    pilot_sc_->setText(QString::number(cp.pilot_subcarriers));

    LinkRate rate = carrierLinkRate(in, 0);
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        applyEngineRefusal(rate, state_.engine_status.link_refusal);
    }
    throughput_title_->setText(in.carrier2.enabled ? "THROUGHPUT (CARRIER 1)" : "THROUGHPUT");
    gross_br_->setText(fmtBitrate(cp.gross_bitrate_bps));
    const QString why = QString::fromStdString(rate.refusal);
    fec_br_->setText(rate.ok ? fmtBitrate(rate.gross_bps - rate.repeat_bps - rate.code_bps)
                             : QString("—"));
    net_br_->setText(rate.ok ? fmtBitrate(rate.net_bps) : QString("—"));
    spec_eff_->setText(rate.ok ? QString("%1 bps/Hz").arg(rate.spectral_eff, 0, 'f', 2)
                               : QString("—"));
    fec_br_->setToolTip(why);
    net_br_->setToolTip(why);
    spec_eff_->setToolTip(why);
    sig_bw_->setText(QString("%1 kHz")
        .arg(cp.signal_bandwidth_hz / 1000.f, 0, 'f', 1));
    if (configured_bw_hz > 0.f) {
        configured_bw_->setText(QString("%1 kHz")
            .arg(configured_bw_hz / 1000.f, 0, 'f', 1));
    } else {
        configured_bw_->setText("auto");
    }
    QString over = QString("CP %1%  ·  Pilot %2%")
        .arg(cp.cp_overhead_pct,    0, 'f', 1)
        .arg(cp.pilot_overhead_pct, 0, 'f', 1);
    if (rate.ok) {
        over += QString("\nGross to net: ");
        if (rate.repeat_bps > 0.0)
            over += QString("repeats %1  ·  ").arg(fmtBitrate(rate.repeat_bps));
        over += QString("code %1  ·  outer code %2  ·  preambles %3  ·  packets %4")
            .arg(fmtBitrate(rate.code_bps))
            .arg(rate.outer_code ? fmtBitrate(rate.outer_bps) : QString("none"))
            .arg(fmtBitrate(rate.preamble_bps))
            .arg(fmtBitrate(rate.packet_bps));
    }
    overheads_->setText(over);
    overheads_->setToolTip(rate.ok
        ? QString("CP and Pilot are already outside the gross rate. Packets: the header "
                  "and check of each codeword, and cells left over that hold no data.")
        : why);

    refreshLive();
}

void InfoPanel::refreshLive() {
    // Runs on every stats tick (30 Hz) as well as after a config change:
    // the hierarchical-layer block and the engine block describe the
    // running receiver, and they used to be refreshed only when the
    // configuration changed, so the layer badge never followed the signal.
    ModemStats   st;
    EngineStatus es;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        st = state_.stats;
        es = state_.engine_status;
    }
    refreshEngine(es);
    refreshCarrier2(es.carrier2);
    const std::string coming = modeChangeLines(st, es.carrier2.enabled ? &es.carrier2.stats : nullptr);
    eng_change_->setText(coming.empty() ? QString("—") : QString::fromStdString(coming));

    // ---- Hierarchical-layer status ----
    // Badge: 0 = disabled, 1 = stereo, 2 = mono fallback, 3 = loss. Its
    // stylesheet is only rewritten when the state changes — setStyleSheet
    // re-resolves the style every call, which is wasted work at 30 Hz.
    const int badge = !st.hier_active                 ? 0
                    : (st.hp_locked && st.lp_locked)  ? 1
                    : st.hp_locked                    ? 2
                                                      : 3;
    if (badge != hier_badge_state_) {
        hier_badge_state_ = badge;
        static const char* const kText[] = {
            "disabled", "STEREO  (HP + LP)", "MONO FALLBACK  (HP only)",
            "LOSS  (HP failed)" };
        static const char* const kStyle[] = {
            "QLabel { padding:6px; border-radius:4px; background:#2C2C36; "
            "color:#8E8E93; font-weight:bold; }",
            "QLabel { padding:6px; border-radius:4px; "
            "background:#0A4F1E; color:#30D158; font-weight:bold; }",
            "QLabel { padding:6px; border-radius:4px; "
            "background:#4F3D0A; color:#FF9F0A; font-weight:bold; }",
            "QLabel { padding:6px; border-radius:4px; "
            "background:#4F0A0A; color:#FF453A; font-weight:bold; }" };
        hier_badge_->setText(QString::fromLatin1(kText[badge]));
        hier_badge_->setStyleSheet(QString::fromLatin1(kStyle[badge]));
    }
    if (!st.hier_active) {
        hp_status_->setText("—");
        lp_status_->setText("—");
        hp_frames_->setText("—");
        lp_frames_->setText("—");
    } else {
        hp_status_->setText(QString("%1   ·   |LLR| = %2")
            .arg(st.hp_locked ? "LOCKED" : "FAIL")
            .arg(st.hp_avg_llr_mag, 0, 'f', 2));
        lp_status_->setText(QString("%1   ·   |LLR| = %2")
            .arg(st.lp_locked ? "LOCKED" : "FAIL")
            .arg(st.lp_avg_llr_mag, 0, 'f', 2));
        hp_frames_->setText(QString("%1 / %2")
            .arg(st.hp_frames_ok).arg(st.hp_frames_bad));
        lp_frames_->setText(QString("%1 / %2")
            .arg(st.lp_frames_ok).arg(st.lp_frames_bad));
    }
}

void InfoPanel::refreshCarrier2(const CarrierReadout& c2) {
    c2_box_->setVisible(c2.enabled);
    if (!c2.enabled) return;

    c2_state_->setText(c2.running ? "Running" : "Not running (refused)");

    const LinkMode* lm = linkMode(c2.tx_mode);
    c2_mode_->setText(lm ? QString("%1  ·  rate %2")
                               .arg(modulationName(lm->mod))
                               .arg(fecRateName(lm->rate))
                         : QString("—"));

    QStringList sl;
    for (int i = 0; i < 32; ++i)
        if (c2.stream_mask & (1u << i)) sl << QString::number(i);
    c2_streams_->setText(sl.isEmpty() ? QString("—") : sl.join(", "));

    uint8_t pin_k = 0;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        pin_k = state_.carrier2.frame.profile_long_syms;
    }
    c2_shape_->setText(pin_k == 0 ? QString("automatic")
                                  : QString("pinned: long_syms %1").arg(static_cast<int>(pin_k)));

    c2_sync_->setText(c2.running ? QString::fromStdString(rxStatusText(c2.stats))
                                 : QStringLiteral("—"));
    c2_snr_->setText(std::isfinite(c2.stats.snr_db)
        ? QString("%1 dB").arg(c2.stats.snr_db, 0, 'f', 1) : QString("—"));
    if (!std::isfinite(c2.stats.ber_estimate))
        c2_fer_->setText("—");
    else if (c2.stats.ber_estimate < 1e-9f)
        c2_fer_->setText("< 1e-9");
    else
        c2_fer_->setText(QString("%1").arg(c2.stats.ber_estimate, 0, 'e', 2));
    c2_frames_->setText(QString("%1 / %2")
        .arg(static_cast<qulonglong>(c2.stats.frames_ok))
        .arg(static_cast<qulonglong>(c2.stats.frames_bad)));
    c2_level_->setText(c2.running && std::isfinite(c2.level_db)
        ? QString("%1 dB").arg(c2.level_db, 0, 'f', 1) : QString("—"));
    c2_payload_->setText(c2.frame_payload_bytes > 0
        ? QString("%1 B audio").arg(c2.frame_payload_bytes) : QString("—"));
    c2_note_->setText(c2.note.empty()
        ? QString("—") : QString::fromStdString(c2.note));
}

void InfoPanel::refreshEngine(const EngineStatus& es) {
    // Outer code: what the mode on the air wraps each LDPC payload in. A
    // payload over 255 bytes takes two byte-interleaved RS codewords.
    if (es.rs_codewords > 0) {
        eng_outer_->setText(QString("Reed-Solomon  ·  %1 codeword%2, %3 B parity")
            .arg(es.rs_codewords)
            .arg(es.rs_codewords == 1 ? "" : "s")
            .arg(es.rs_parity_bytes));
    } else {
        eng_outer_->setText(es.ldpc_payload_bytes > 0 ? QString("none for this mode")
                                                      : QString("—"));
    }
    eng_outer_->setToolTip(
        "Reed-Solomon outer code of the mode on the air, as the mode table "
        "gives it. Codewords are accepted on their CRC.");

    eng_payload_->setText(es.ldpc_payload_bytes > 0
        ? QString("%1 B audio  ·  %2 B LDPC payload")
              .arg(es.frame_payload_bytes).arg(es.ldpc_payload_bytes)
        : QString("—"));

    // Inner decoder: ORBGRAND is refused wherever its query budget cannot
    // cover the code, and the engine says why.
    QString dec;
    if (es.orbgrand_active)          dec = "ORBGRAND (BP fallback)";
    else if (es.orbgrand_requested)  dec = "Layered min-sum BP  (ORBGRAND refused)";
    else                             dec = "Layered min-sum BP";
    // The engine's own sentence is shown on the row, not only in the
    // tooltip: a refused request has to be seen without hovering.
    if (!es.decoder_note.empty()) {
        dec += "\n" + QString::fromStdString(es.decoder_note);
    }
    eng_decoder_->setWordWrap(true);
    eng_decoder_->setText(dec);
    eng_decoder_->setToolTip(es.decoder_note.empty()
        ? QString("The decoder the receive chain is running.")
        : QString::fromStdString(es.decoder_note));

    QString hier = !es.hier_active ? QString("off")
                 : es.hier_ms      ? QString("on  ·  Mid/Side, two codewords")
                                   : QString("on  ·  HP/LP bit split");
    if (!es.hier_note.empty()) {
        hier += "\n" + QString::fromStdString(es.hier_note);
    }
    eng_hier_->setWordWrap(true);
    eng_hier_->setText(hier);
    eng_hier_->setToolTip(es.hier_note.empty()
        ? QString("Hierarchical modulation as the engine built it.")
        : QString::fromStdString(es.hier_note));

    if (es.tx_lpf_taps == 0 && es.rx_lpf_taps == 0) {
        eng_filters_->setText("none  (complex baseband)");
    } else {
        eng_filters_->setText(QString("TX %1 / RX %2 taps%3")
            .arg(es.tx_lpf_taps).arg(es.rx_lpf_taps)
            .arg(es.lpf_over_budget ? "  ·  over CP budget" : ""));
    }
    eng_filters_->setToolTip(
        "Real-IF converter lowpass lengths chosen for the occupied carriers. "
        "\"Over CP budget\" means the image rejection needed a filter pair "
        "whose combined span exceeds half the cyclic prefix; the receiver "
        "tolerates it, at some EVM cost at small FFT sizes.");

    // The queue figure only means something while the device drains it: a
    // stopped or stalled device leaves it at its last value.
    static const char* const kRadio[] = {
        "", "", "  ·  DEVICE STOPPED (retrying)", "  ·  OUTPUT NOT DRAINING" };
    const int radio = (es.radio_audio_state >= 0 && es.radio_audio_state <= 3)
                    ? es.radio_audio_state : 0;
    eng_queue_->setText(QString("%1 ms  ·  short writes %2%3")
        .arg(es.tx_queue_ms, 0, 'f', 0).arg(es.tx_short_writes)
        .arg(QString::fromUtf8(kRadio[radio])));
    eng_queue_->setToolTip(
        "Transmit audio queued ahead of the radio's output device. \"Device "
        "stopped\": the system stopped the device (unplugged, audio service "
        "restart) and the engine is reopening it. \"Output not draining\": "
        "the device is open but has not consumed a sample for a second, so "
        "nothing is going on the air.");
    eng_xruns_->setText(QString("capture %1  ·  playback %2  ·  resyncs %3")
        .arg(es.capture_overruns).arg(es.playback_underruns)
        .arg(es.resyncs_forced));

    QStringList prot;
    for (size_t i = 0; i < es.stream_protection.size(); ++i) {
        if (es.stream_protection[i].empty()) continue;
        QString line = QString("S%1: %2").arg(i)
                           .arg(QString::fromStdString(es.stream_protection[i]));
        if (es.stream_dropped_packets[i] > 0) {
            line += QString("  ·  %1 Opus frames dropped")
                        .arg(es.stream_dropped_packets[i]);
        }
        prot << line;
    }
    if (prot.isEmpty() && es.audio_dropped_packets > 0) {
        prot << QString("%1 Opus frames dropped").arg(es.audio_dropped_packets);
    }
    eng_protect_->setText(prot.isEmpty() ? QString("—") : prot.join("\n"));
    eng_protect_->setToolTip(
        "Opus loss protection each enabled stream's encoder is really "
        "embedding: \"Inband FEC\" (voice streams, SILK path), \"DRED\", "
        "both, or \"PLC only\" (concealment, nothing redundant sent). "
        "\"Opus frames dropped\" counts transmit audio the frames had no "
        "room for since the last rebuild: the streams ask for more than the "
        "transport carries.");

    eng_notice_->setText(es.last_notice.empty()
        ? QString("—") : QString::fromStdString(es.last_notice));
}

} // namespace gw
