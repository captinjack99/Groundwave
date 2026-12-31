/**
 * @file tx_panel.cpp
 */
#include "tx_panel.hpp"
#include "../../include/link_rate.hpp"
#include "../../include/rx_status.hpp"

#include <algorithm>  // std::min
#include <cmath>      // std::ceil / std::lround (not transitive under libc++)
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QSizePolicy>
#include <QFrame>
#include <QAbstractItemView>

namespace gw {

namespace {
// Format a sample rate as "48 kHz" / "44.1 kHz". Integer r/1000 mislabeled
// non-1000-multiple HW-probe rates (44100 → "44 kHz").
QString srLabel(uint32_t r) {
    if (r % 1000u == 0u) return QString("%1 kHz").arg(r / 1000u);
    return QString("%1 kHz").arg(r / 1000.0, 0, 'f', 1);
}

// The bandwidth "auto" stands for: autoSignalBandwidthHz, the one rule every
// automatic bandwidth in the project follows (the engine, the configuration
// loader, and the command-line tools resolve a signal_bw of 0 to the same
// value). Returns 0 when the center is outside (0, Nyquist).
int autoBandwidthHz(uint32_t device_rate, float fc) {
    const double sr = static_cast<double>(device_rate ? device_rate : 48000u);
    return static_cast<int>(std::floor(autoSignalBandwidthHz(sr, fc)));
}

// The rate of the converters: the band the carrier is placed in (center,
// bandwidth, Nyquist) is the device's, whatever OFDM rate the carrier's
// numerology runs at. Caller holds state.mtx.
uint32_t deviceRateOf(const AppState& s) {
    if (s.modem.sample_rate) return s.modem.sample_rate;
    return s.ofdm.sample_rate ? s.ofdm.sample_rate : 48000u;
}

// The first entry of the rate combo. Its item data is 0, which no rate is.
QString automaticLabel(uint32_t resolved_hz) {
    QString s = "Automatic (the devices' own rate)";
    if (resolved_hz > 0) s += QString(": %1").arg(srLabel(resolved_hz));
    return s;
}

// Tooltip of the Automatic entry: the rule, and the resampled direction when
// the devices share no rate.
QString automaticTip(const QString& resample_note) {
    QString t = "The rate both devices list, highest first. When they share "
                "none, the higher of the two devices' rates is used and the "
                "audio system resamples the other device.";
    if (!resample_note.isEmpty()) t += "\n" + resample_note;
    return t;
}

constexpr const char* kSampleRateTip =
    "Audio sample rate (Hz). Automatic uses the highest rate the selected "
    "playback and capture devices both list; when they share none, the higher "
    "of the two devices' rates, and the audio system resamples the other "
    "device. Picking a rate by hand keeps that rate. The rate sets the "
    "available passband: Fc + BW/2 must fit under SR/2 (Nyquist). The list "
    "is populated from the selected HW device's reported native rates when "
    "available.";
} // anonymous

// =========================================================================
// Helper builders
// =========================================================================

QLabel* TxPanel::makeSectionLabel(const QString& text) {
    auto* l = new QLabel(text.toUpper());
    l->setObjectName("sectionTitle");
    return l;
}

QLabel* TxPanel::makeValueLabel(const QString& text) {
    auto* l = new QLabel(text);
    l->setObjectName("valueLabel");
    return l;
}

// =========================================================================
// Construction
// =========================================================================

TxPanel::TxPanel(AppState& state, QWidget* parent)
    : QWidget(parent), state_(state)
{
    buildUi();
    refreshFromState();
}

void TxPanel::buildUi() {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING);
    root->setSpacing(style::dim::ITEM_SPACING);

    // --- TX Enable ---
    tx_btn_ = new QPushButton("TX  OFF");
    tx_btn_->setObjectName("txBtn");
    tx_btn_->setProperty("active", false);
    tx_btn_->setMinimumHeight(36);
    tx_btn_->setFont([]{ QFont f; f.setPixelSize(12); f.setLetterSpacing(QFont::AbsoluteSpacing, 1.0); return f; }());
    tx_btn_->setToolTip(
        "Master transmit enable (F5). When OFF, no frames are generated: "
        "in loopback mode the receiver idles until TX is keyed again. "
        "Use Ctrl+1…Ctrl+9 and Ctrl+0 to load presets.");
    root->addWidget(tx_btn_);
    connect(tx_btn_, &QPushButton::clicked, this, &TxPanel::onTxToggle);
    change_label_ = new QLabel;
    change_label_->setObjectName("tx_change_line");
    change_label_->setWordWrap(true);
    change_label_->setVisible(false);
    root->addWidget(change_label_);

    auto addSep = [&]() {
        auto* line = new QFrame;
        line->setFrameShape(QFrame::HLine);
        line->setStyleSheet("background: #1C1C28; max-height: 1px; border: none;");
        root->addSpacing(4);
        root->addWidget(line);
        root->addSpacing(2);
    };

    // Form-style row: fixed-width label on the left, flex control on right.
    // Label width tightened from 56 → 44 so the dock at minimum width
    // (300 px less ~24 px padding) still leaves the control comfortable
    // room. Spacing reduced from 8 → 6 px for the same reason.
    auto addRow = [&](const QString& label, QWidget* ctrl) {
        auto* row = new QHBoxLayout;
        row->setSpacing(style::dim::ITEM_SPACING);
        auto* lbl = new QLabel(label);
        lbl->setFixedWidth(44);
        row->addWidget(lbl);
        row->addWidget(ctrl, 1);
        root->addLayout(row);
    };

    // --- Modulation ---
    addSep();
    root->addWidget(makeSectionLabel("Modulation & FEC"));

    mod_combo_ = new QComboBox;
    for (const char* s : {"BPSK","QPSK","QAM-16","QAM-64","QAM-256","QAM-1024","QAM-4096"})
        mod_combo_->addItem(s);
    mod_combo_->setToolTip(
        "Constellation per subcarrier. Higher order = more bits/symbol but "
        "needs higher SNR. Rough thresholds (uncoded): BPSK ~3 dB, QPSK ~6 dB, "
        "16-QAM ~12 dB, 64-QAM ~18 dB, 256-QAM ~24 dB, 1024-QAM ~30 dB.");

    // Modulation row.
    {
        auto* row = new QHBoxLayout;
        row->setSpacing(style::dim::ITEM_SPACING);
        auto* lbl = new QLabel("Mod");
        lbl->setFixedWidth(44);
        row->addWidget(lbl);
        row->addWidget(mod_combo_, 1);
        stereo_btn_ = new QPushButton("Stereo…");
        stereo_btn_->setObjectName("stereoBtn");
        // Not checkable: a click opens the dialog, and the lit state says
        // what is set (refreshStereo).
        stereo_btn_->setToolTip(
            "Send the program as Mid on a strong layer and Side on a weak one. "
            "While this is on, the button is lit and the modulation and code "
            "rate come from the chosen stereo mode.");
        connect(stereo_btn_, &QPushButton::clicked, this, [this]() { emit stereoRequested(); });
        row->addWidget(stereo_btn_);
        root->addLayout(row);
    }
    stereo_status_ = makeValueLabel("Two layers: off");
    stereo_status_->setObjectName("stereo_status");
    stereo_status_->setWordWrap(true);
    root->addWidget(stereo_status_);

    connect(mod_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &TxPanel::onModChanged);

    fec_combo_ = new QComboBox;
    // No "None" entry: the engine has no uncoded transport path
    // (buildLDPCMatrix/encoder have no FECRate::None case — it fell through
    // to Rate_1_2), so offering it was a setting the engine could not
    // honor. Every listed rate maps 1:1 to a real LDPC code.
    for (const char* s : {"1/4","1/3","2/5","1/2","3/5","2/3","3/4","4/5","5/6","8/9","9/10"})
        fec_combo_->addItem(s);
    fec_combo_->setToolTip(
        "LDPC code rate (info / total). Lower rate = stronger error "
        "correction at the cost of throughput. 1/2 is a balanced default; "
        "1/4 for very weak links; 9/10 for near-Shannon-limit clean links.");
    addRow("FEC", fec_combo_);
    connect(fec_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &TxPanel::onFecChanged);

    // Preamble length. Automatic (0) derives it from the plan; a pinned value must
    // be the same at both ends of a link.
    long_syms_spin_ = new QSpinBox;
    long_syms_spin_->setRange(0, 16);
    long_syms_spin_->setSpecialValueText("automatic");
    long_syms_spin_->setKeyboardTracking(false);
    long_syms_spin_->setToolTip(
        "Long preamble symbols (2 to 16). Automatic derives the count from the "
        "plan's modes; a pinned count must be the same at both ends of a link, "
        "and not below the count its most robust mode needs to acquire its "
        "preamble (shown below).");
    addRow("Pre", long_syms_spin_);
    profile_label_ = makeValueLabel("");
    profile_label_->setWordWrap(true);
    root->addWidget(profile_label_);
    connect(long_syms_spin_, QOverload<int>::of(&QSpinBox::valueChanged),
            this, [this](int) { onFrameProfileChanged(); });

    // Which preambles the station sends. The item data is the AirPreambles value.
    preambles_combo_ = new QComboBox;
    preambles_combo_->setObjectName("preamblesCombo");
    preambles_combo_->addItem("At the start and once per superframe", static_cast<int>(AirPreambles::Beacon));
    preambles_combo_->addItem("Repeated", static_cast<int>(AirPreambles::Cadence));
    preambles_combo_->addItem("At the start only", static_cast<int>(AirPreambles::None));
    preambles_combo_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    preambles_combo_->setMinimumContentsLength(12);
    preambles_combo_->view()->setMinimumWidth(
        preambles_combo_->fontMetrics().horizontalAdvance(preambles_combo_->itemText(0)) + 40);
    preambles_combo_->setToolTip(
        "How often the station sends a preamble, a short known signal to tune in by. "
        "\"Repeated\" is about one a second. Receivers also tune in without one and need "
        "no setting; fewer preambles leave more of the air time for audio. With \"At the "
        "start only\", a receiver run with --no-pilot-search (command-line tools) finds "
        "the station only from its start.");
    addRow("Send pre", preambles_combo_);
    connect(preambles_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { onPreamblesChanged(); });

    // --- OFDM ---
    addSep();
    root->addWidget(makeSectionLabel("OFDM Parameters"));

    cp_combo_ = new QComboBox;
    for (const char* s : {"1/4","1/8","1/16","1/32"}) cp_combo_->addItem(s);
    cp_combo_->setToolTip(
        "Cyclic-prefix fraction of FFT size. Longer CP tolerates more "
        "multipath delay spread but wastes airtime. 1/8 is the default; "
        "1/4 for heavy multipath / SCA mountain paths; 1/32 for clean "
        "wired or LOS links.");
    addRow("CP", cp_combo_);
    connect(cp_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &TxPanel::onCpChanged);

    fft_combo_ = new QComboBox;
    for (const char* s : {"64","128","256","512","1024","2048","4096","8192","16384"})
        fft_combo_->addItem(s);
    fft_combo_->setToolTip(
        "OFDM FFT size = number of subcarriers. Larger FFT = finer "
        "subcarrier spacing (better frequency selectivity, more multipath "
        "robustness) but longer symbol time and higher DSP cost. 256 is a "
        "good default at 48 kHz; scale up with sample rate.");
    addRow("FFT", fft_combo_);
    connect(fft_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &TxPanel::onFftSizeChanged);

    sr_combo_ = new QComboBox;
    // Each entry stores the rate (Hz) as item data so we can swap the
    // contents at runtime via setAvailableSampleRates() without re-mapping
    // index → rate by hand. Default list is the typical soundcard rates;
    // a HW-device probe will replace this with what the device actually
    // supports when a device is selected. Entry 0 is "Automatic" (item data
    // 0); picking it leaves the rates alone and sets the automatic flag.
    sr_combo_->addItem(automaticLabel(0), QVariant::fromValue(0u));
    for (uint32_t r : {48000u, 96000u, 192000u, 384000u, 768000u}) {
        sr_combo_->addItem(srLabel(r),
                            QVariant::fromValue(r));
    }
    sr_combo_->setToolTip(QString::fromLatin1(kSampleRateTip));
    addRow("Rate", sr_combo_);
    connect(sr_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &TxPanel::onSampleRateChanged);

    // --- Output ---
    addSep();
    root->addWidget(makeSectionLabel("Output"));

    {
        auto* row = new QHBoxLayout;
        row->setSpacing(style::dim::ITEM_SPACING);
        auto* lbl = new QLabel("Gain");
        lbl->setFixedWidth(44);
        gain_slider_ = new QSlider(Qt::Horizontal);
        gain_slider_->setRange(-200, 60);   // x0.1 → -20.0 to +6.0 dB
        gain_slider_->setValue(0);
        gain_slider_->setToolTip(
            "TX output gain in dB. Applied to the upconverted passband "
            "before the soundcard. Above 0 dB may saturate the output; "
            "use the TX meter to verify peaks stay below clip.");
        gain_label_ = makeValueLabel("0.0 dB");
        gain_label_->setFixedWidth(48);
        gain_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        row->addWidget(lbl);
        row->addWidget(gain_slider_, 1);
        row->addWidget(gain_label_);
        root->addLayout(row);
        connect(gain_slider_, &QSlider::valueChanged, this, &TxPanel::onGainChanged);
    }

    // --- RF tuning: center frequency + signal bandwidth ---
    addSep();
    root->addWidget(makeSectionLabel("RF Tuning"));

    // Channel preset row — SCA frequency plans + custom slots.
    // These match common FM-broadcast subsidiary channel allocations:
    //   67 kHz SCA: bandwidth 7.5–10 kHz, sits above L–R DSB (53 kHz) and RDS (57 kHz)
    //   92 kHz SCA: wider channel up to ~11 kHz, common for second SCA
    // For SDR / RF use cases, also include a few HF-style narrowband slots.
    {
        auto* row = new QHBoxLayout;
        row->setSpacing(style::dim::ITEM_SPACING);
        auto* lbl = new QLabel("Channel");
        lbl->setFixedWidth(44);
        channel_preset_ = new QComboBox;
        channel_preset_->setToolTip(
            "Common channel allocations. 67/92 kHz SCA: FM-broadcast "
            "subsidiary channels above L–R DSB (53 kHz) and RDS (57 kHz). "
            "Super-Wide: 61 to 95.5 kHz, the most data above RDS on a 192 kHz "
            "device. FCC limit: 61 to 99 kHz, up to the edge of what the FCC "
            "allows a station with stereo and RDS. Mono station: 20 to 99 kHz, "
            "for a station that gives up stereo, its pilot, and RDS. Both need "
            "a 384 kHz device. HF narrowband: a 3 kHz channel at 12 kHz. A channel sets the "
            "rate, FFT size, prefix, and pilots, and the mode only when "
            "the one in use cannot carry a voice stream there.");
        channel_preset_->addItem("Custom",                 QVariant());          // 0
        channel_preset_->addItem("SCA 67 kHz (narrow, 7.5 kHz)",   QVariant());          // 1
        channel_preset_->addItem("SCA 67 kHz (wide, 10 kHz)",     QVariant());          // 2
        channel_preset_->addItem("SCA 92 kHz (narrow, 7 kHz)",   QVariant());          // 3
        channel_preset_->addItem("SCA 90.5 kHz (wide, 10 kHz)",     QVariant());          // 4
        channel_preset_->addItem("SCA Super-Wide 61–95.5 kHz", QVariant());          // 5
        channel_preset_->addItem("SCA FCC limit 61–99 kHz (with stereo, RDS)", QVariant());  // 6
        channel_preset_->addItem("Mono station 20–99 kHz (no stereo, no RDS)", QVariant());  // 7
        channel_preset_->addItem("L+R Mono (0.3–15 kHz)",   QVariant());          // 8
        channel_preset_->addItem("HF Narrowband (12 kHz, 3 kHz)", QVariant());           // 9
        channel_preset_->addItem("Wide 0.3–23.7 kHz",    QVariant());           // 10
        row->addWidget(lbl);
        row->addWidget(channel_preset_, 1);
        root->addLayout(row);
        connect(channel_preset_,
                QOverload<int>::of(&QComboBox::currentIndexChanged),
                this, &TxPanel::onChannelPresetSelected);
    // Picking the entry already shown changes no index, only activates it:
    // that sets the channel again too.
    connect(channel_preset_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this](int) { channel_index_moved_ = true; });
    connect(channel_preset_, QOverload<int>::of(&QComboBox::activated), this, [this](int idx) {
        if (!channel_index_moved_) onChannelPresetSelected(idx);
        channel_index_moved_ = false;
    });
    connect(this, &TxPanel::configChanged, this, &TxPanel::syncChannelList);
    }

    // Fc row: slider (coarse drag) + spinbox (1-Hz precision typing).
    // The duplicate kHz label (freq_label_) used to live here too but
    // was visually redundant with the spinbox — the spinbox shows raw
    // Hz which is the editable, unambiguous form. freq_label_ is still
    // updated in code paths for any external consumer / future use,
    // just not displayed in this row.
    {
        auto* row = new QHBoxLayout;
        row->setSpacing(style::dim::ITEM_SPACING);
        auto* lbl = new QLabel("Fc");
        lbl->setFixedWidth(44);
        freq_slider_ = new QSlider(Qt::Horizontal);
        freq_slider_->setRange(0, 24000);
        freq_slider_->setSingleStep(100);
        freq_slider_->setPageStep(1000);
        freq_slider_->setValue(12000);
        const QString fc_tip =
            "Center frequency of the OFDM signal (Hz). The complex baseband "
            "is upconverted to Fc on TX and downconverted on RX. Fc + BW/2 "
            "must stay under SR/2 (Nyquist) or 'Auto-clamp' will snap it.";
        freq_slider_->setToolTip(fc_tip);
        freq_spin_ = new QSpinBox;
        freq_spin_->setRange(0, 24000);
        freq_spin_->setSingleStep(100);
        freq_spin_->setSuffix(" Hz");
        freq_spin_->setValue(12000);
        freq_spin_->setMinimumWidth(88);
        freq_spin_->setMaximumWidth(110);
        freq_spin_->setAccelerated(true);
        freq_spin_->setToolTip(fc_tip);
        // freq_label_ is no longer displayed; kept alive as a member
        // because external slots reference it.
        freq_label_ = makeValueLabel("12.0 kHz");
        freq_label_->setVisible(false);
        row->addWidget(lbl);
        row->addWidget(freq_slider_, 1);
        row->addWidget(freq_spin_);
        root->addLayout(row);
        connect(freq_slider_, &QSlider::valueChanged,
                this, &TxPanel::onFreqChanged);
        connect(freq_spin_, QOverload<int>::of(&QSpinBox::valueChanged),
                this, &TxPanel::onFreqChanged);
    }

    // Bandwidth row: same pattern, capped at SR/2 (Nyquist).
    // The "Auto" button snaps BW to the OFDM occupied bandwidth
    // (subcarrier_spacing × active_subcarriers) so the analog filter exactly
    // matches the digital signal — this is the optimal setting in nearly all
    // cases, so we expose it as a one-click action instead of doing it
    // implicitly (the user may want narrower, e.g. for spectrum-mask testing).
    {
        auto* row = new QHBoxLayout;
        row->setSpacing(style::dim::ITEM_SPACING);
        auto* lbl = new QLabel("BW");
        lbl->setFixedWidth(44);
        bw_slider_ = new QSlider(Qt::Horizontal);
        bw_slider_->setRange(500, 24000);
        bw_slider_->setSingleStep(100);
        bw_slider_->setPageStep(1000);
        bw_slider_->setValue(20000);
        const QString bw_tip =
            "Signal bandwidth (Hz). The subcarrier allocation widens its "
            "guard bands so the active carriers occupy no more than this "
            "(the allocation keeps a minimum carrier count, so a very "
            "narrow setting on a small FFT can still occupy more). The "
            "converter filters are designed from the occupied carriers, "
            "not from this number. Click 'Auto' for the widest allocation "
            "that fits around the center frequency.";
        bw_slider_->setToolTip(bw_tip);
        bw_spin_ = new QSpinBox;
        bw_spin_->setRange(500, 24000);
        bw_spin_->setSingleStep(100);
        bw_spin_->setSuffix(" Hz");
        bw_spin_->setValue(20000);
        bw_spin_->setMinimumWidth(88);
        bw_spin_->setMaximumWidth(110);
        bw_spin_->setAccelerated(true);
        bw_spin_->setToolTip(bw_tip);
        auto* auto_btn = new QPushButton("Auto");
        auto_btn->setToolTip("Snap BW to OFDM occupied bandwidth\n"
                              "(subcarrier_spacing × active_subcarriers)");
        auto_btn->setFixedWidth(44);
        row->addWidget(lbl);
        row->addWidget(bw_slider_, 1);
        row->addWidget(bw_spin_);
        row->addWidget(auto_btn);
        root->addLayout(row);
        connect(bw_slider_, &QSlider::valueChanged,
                this, &TxPanel::onBandwidthChanged);
        connect(bw_spin_, QOverload<int>::of(&QSpinBox::valueChanged),
                this, &TxPanel::onBandwidthChanged);
        connect(auto_btn, &QPushButton::clicked,
                this, &TxPanel::onAutoBandwidth);
    }

    // Live band-edge readout + auto-clamp toggle
    {
        auto* row = new QHBoxLayout;
        row->setSpacing(8);
        band_label_ = makeValueLabel("Band: — kHz");
        band_label_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        center_in_band_ = new QCheckBox("Auto-clamp to Nyquist");
        center_in_band_->setChecked(true);
        center_in_band_->setToolTip(
            "When ON, Fc is automatically clamped so the band edges "
            "(Fc ± BW/2) stay inside 0…SR/2. Turn off if you intentionally "
            "want to place the signal partly outside Nyquist for testing.");
        row->addWidget(band_label_, 1);
        row->addWidget(center_in_band_);
        root->addLayout(row);
        connect(center_in_band_, &QCheckBox::toggled,
                this, &TxPanel::onCenterInBandToggled);
    }

    // --- Preset indicator ---
    addSep();
    preset_label_ = new QLabel("Preset: Standard");
    preset_label_->setObjectName("valueLabel");
    preset_label_->setAlignment(Qt::AlignCenter);
    root->addWidget(preset_label_);

    root->addStretch();
}

// =========================================================================
// Refresh
// =========================================================================

void TxPanel::refreshRanges() {
    // Pull current sample rate under the lock to compute Nyquist.
    uint32_t sr;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        sr = deviceRateOf(state_);
    }
    int nyquist = static_cast<int>(sr / 2u);

    // Fc: 0..Nyquist (typically Fc + BW/2 ≤ Nyquist; the spinbox/slider
    // edit will be clamped further when BW is known).
    freq_slider_->blockSignals(true);
    freq_spin_->blockSignals(true);
    freq_slider_->setRange(0, nyquist);
    freq_spin_->setRange(0, nyquist);
    freq_slider_->blockSignals(false);
    freq_spin_->blockSignals(false);

    // BW: minimum 200 Hz so the LPF design stays sane; max = Nyquist
    bw_slider_->blockSignals(true);
    bw_spin_->blockSignals(true);
    bw_slider_->setRange(200, nyquist);
    bw_spin_->setRange(200, nyquist);
    bw_slider_->blockSignals(false);
    bw_spin_->blockSignals(false);
}

void TxPanel::refreshBandLabel() {
    int fc = freq_spin_->value();
    int bw = bw_spin_->value();
    int lo = fc - bw / 2;
    int hi = fc + bw / 2;
    int nyq;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        nyq = static_cast<int>(deviceRateOf(state_) / 2);
    }
    bool out_of_band = (lo < 0) || (hi > nyq);
    QString text = QString("Band: %1 – %2 kHz   (Nyquist %3 kHz)")
        .arg(lo / 1000.f, 0, 'f', 2)
        .arg(hi / 1000.f, 0, 'f', 2)
        .arg(nyq / 1000.f, 0, 'f', 1);
    if (out_of_band) {
        text += "  ⚠";
        band_label_->setStyleSheet("color:#FF453A;");
    } else {
        band_label_->setStyleSheet("");
    }
    band_label_->setText(text);
}

void TxPanel::refreshFromState() {
    syncChannelList();
    updating_ = true;

    // Snapshot engine-shared config under the lock. The engine thread shares
    // ofdm.modulation / frame.fec_rate, so reading them unlocked is a data
    // race (torn enum reads). Snapshot all
    // fields the body needs, then drive the widgets from locals.
    // refreshRanges()/refreshBandLabel() lock state_.mtx internally, so we
    // must release the lock before calling them (non-recursive mutex).
    OFDMParams         s_ofdm;
    FrameParams        s_frame;
    Modulation         s_mod;
    FECRate            s_fec;
    CyclicPrefix       s_cp;
    uint16_t           s_fft;
    uint32_t           s_sr;
    bool               s_sr_auto;
    float              s_gain, s_fc, s_bw;
    bool               s_tx_on;
    int                s_preset_slot;
    bool               s_preset_mod;
    std::string        s_preset_name;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        s_ofdm        = state_.ofdm;
        s_frame       = state_.frame;
        s_mod         = state_.ofdm.modulation;
        s_fec         = state_.frame.fec_rate;
        s_cp          = state_.ofdm.cyclic_prefix;
        s_fft         = state_.ofdm.fft_size;
        s_sr          = deviceRateOf(state_);
        s_sr_auto     = state_.device_rate_automatic;
        s_gain       = state_.tx_gain_db;
        s_fc          = state_.modem.center_freq;
        s_bw          = state_.modem.signal_bw;
        s_tx_on       = state_.tx_enabled;
        s_preset_slot = state_.active_preset_slot;
        s_preset_mod  = state_.preset_modified;
        if (s_preset_slot >= 0)
            s_preset_name =
                state_.presets[static_cast<size_t>(s_preset_slot)].name;
    }

    // Block signals during population
    const bool blocked = true;
    mod_combo_->blockSignals(blocked);
    fec_combo_->blockSignals(blocked);
    long_syms_spin_->blockSignals(blocked);
    preambles_combo_->blockSignals(blocked);
    cp_combo_->blockSignals(blocked);
    fft_combo_->blockSignals(blocked);
    sr_combo_->blockSignals(blocked);
    gain_slider_->blockSignals(blocked);
    freq_slider_->blockSignals(blocked);
    freq_spin_->blockSignals(blocked);
    bw_slider_->blockSignals(blocked);
    bw_spin_->blockSignals(blocked);

    mod_combo_->setCurrentIndex(static_cast<int>(s_mod));
    fec_combo_->setCurrentIndex(static_cast<int>(s_fec) > 10
                                ? 10 : static_cast<int>(s_fec));
    cp_combo_->setCurrentIndex(static_cast<int>(s_cp));

    long_syms_spin_->setValue(static_cast<int>(s_frame.profile_long_syms));
    preambles_combo_->setCurrentIndex(preambles_combo_->findData(static_cast<int>(s_frame.preambles)));
    {
        // The derived count beside the field (for the configured mode), or
        // the sentence that refuses a pinned value.
        const FrameProfileNote note = frameProfileNote(s_ofdm, s_frame);
        if (!note.problem.empty()) {
            profile_label_->setText(QString::fromStdString(note.problem));
            profile_label_->setStyleSheet("color:#FF453A;");
        } else {
            profile_label_->setText(note.derived.empty()
                ? QString()
                : QString("From the plan: %1.").arg(QString::fromStdString(note.derived)));
            profile_label_->setStyleSheet("");
        }
    }

    static const int fft_vals[] = {64,128,256,512,1024,2048,4096,8192,16384};
    int fft_idx = 2;
    for (int i = 0; i < 9; ++i)
        if (s_fft == fft_vals[i]) { fft_idx = i; break; }
    fft_combo_->setCurrentIndex(fft_idx);

    // Find matching rate by item data. If the active rate isn't in the list
    // (e.g. a preset/loaded config set a rate the current HW-device probe
    // dropped from the combo), APPEND it rather than silently snapping to
    // index 0 — otherwise the combo would display a different rate than the
    // engine is actually running, desynced with no indication.
    int sr_idx = -1;
    if (s_sr_auto) {
        sr_idx = 0;                       // the Automatic entry (data 0)
    } else {
        for (int i = 1; i < sr_combo_->count(); ++i) {
            if (sr_combo_->itemData(i).toUInt() == s_sr) { sr_idx = i; break; }
        }
    }
    if (sr_idx < 0 && s_sr > 0) {
        sr_combo_->addItem(QString("%1 Hz").arg(s_sr), s_sr);
        sr_idx = sr_combo_->count() - 1;
    }
    sr_combo_->setCurrentIndex(sr_idx < 0 ? 0 : sr_idx);

    gain_slider_->setValue(static_cast<int>(s_gain * 10.f));

    // Update Fc/BW ranges based on the current sample rate, THEN set values.
    refreshRanges();
    int fc = static_cast<int>(s_fc);
    int bw = static_cast<int>(s_bw);
    if (bw <= 0) {
        // signal_bw == 0 is the config's "auto", and auto means one value
        // everywhere: autoSignalBandwidthHz. SpectrumWidget disables
        // drag-to-tune and the FCC limits on a zero bandwidth, so write the
        // resolved value back so display, state and engine agree.
        bw = autoBandwidthHz(s_sr, s_fc);
        if (bw > 0) {
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.modem.signal_bw   = static_cast<float>(bw);
            state_.ofdm.target_bw_hz = static_cast<float>(bw);
        }
    }
    freq_slider_->setValue(fc);
    freq_spin_->setValue(fc);
    bw_slider_->setValue(bw);
    bw_spin_->setValue(bw);

    mod_combo_->blockSignals(false);
    fec_combo_->blockSignals(false);
    long_syms_spin_->blockSignals(false);
    preambles_combo_->blockSignals(false);
    cp_combo_->blockSignals(false);
    fft_combo_->blockSignals(false);
    sr_combo_->blockSignals(false);
    gain_slider_->blockSignals(false);
    freq_slider_->blockSignals(false);
    freq_spin_->blockSignals(false);
    bw_slider_->blockSignals(false);
    bw_spin_->blockSignals(false);

    // TX button state
    bool on = s_tx_on;
    showTxButton(on);

    refreshStereo();

    gain_label_->setText(QString("%1 dB").arg(s_gain, 0, 'f', 1));
    freq_label_->setText(QString("%1 kHz").arg(fc / 1000.f, 0, 'f', 2));

    refreshBandLabel();

    if (s_preset_slot >= 0) {
        QString name = QString::fromStdString(s_preset_name);
        preset_label_->setText(s_preset_mod
            ? QString("Preset: %1 *").arg(name)
            : QString("Preset: %1").arg(name));
    } else {
        preset_label_->setText("Custom");
    }
    updating_ = false;
}

// =========================================================================
// Slots
// =========================================================================

bool TxPanel::applyEdit(const char* what, const std::function<void(AppState&)>& mutate) {
    std::string problem;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        const OFDMParams   o0 = state_.ofdm;
        const FrameParams  f0 = state_.frame;
        const ModemConfig  m0 = state_.modem;
        const bool plan = state_.plan1.has_value();
        const bool auto0 = state_.device_rate_automatic;
        mutate(state_);
        problem = paramEditProblem(o0, f0, m0, plan,
                                   state_.ofdm, state_.frame, state_.modem);
        if (!problem.empty()) {
            state_.ofdm  = o0;
            state_.frame = f0;
            state_.modem = m0;
            state_.device_rate_automatic = auto0;
        }
    }
    if (!problem.empty()) {
        emit editRejected(QString("%1 not changed: %2")
                              .arg(QString::fromUtf8(what),
                                   QString::fromStdString(problem)));
        return false;
    }
    return true;
}

// Critical: these slots must NOT hold state_.mtx while emitting configChanged()
// or calling refreshFromState(). Connected slots (InfoPanel::refresh, others)
// re-lock the same non-recursive std::mutex, which is undefined behavior and
// crashes the GUI on Windows. Pattern: scope the lock to state mutations only,
// then emit and refresh outside.

void TxPanel::onStatsUpdated(gw::ModemStats stats) {
    std::string coming;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        const CarrierReadout& c2 = state_.engine_status.carrier2;
        coming = txChangeLines(stats, c2.enabled ? &c2.stats : nullptr);
    }
    change_label_->setText(QString::fromStdString(coming));
    change_label_->setVisible(!coming.empty());
}

void TxPanel::showTxButton(bool on) {
    const bool blocked = on && !tx_blocked_.isEmpty();
    tx_btn_->setText(blocked ? "TX ON  ·  NOT SENT" : on ? "TX   ON" : "TX  OFF");
    tx_btn_->setProperty("active", on && !blocked);
    tx_btn_->setStyleSheet(blocked
        ? "QPushButton { background:#3A2A08; color:#FF9F0A; border:1px solid #FF9F0A; }"
        : "");
    if (tx_btn_tip_.isEmpty()) tx_btn_tip_ = tx_btn_->toolTip();
    tx_btn_->setToolTip(blocked                        ? "Keyed, but nothing is sent: " + tx_blocked_
                        : on && !tx_silent_.isEmpty() ? tx_silent_ + "\n\n" + tx_btn_tip_
                                                      : tx_btn_tip_);
    tx_btn_->style()->unpolish(tx_btn_);
    tx_btn_->style()->polish(tx_btn_);
}

void TxPanel::setTxBlocked(const QString& reason, const QString& silent) {
    if (reason == tx_blocked_ && silent == tx_silent_) return;
    tx_blocked_ = reason;
    tx_silent_ = silent;
    bool on;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        on = state_.tx_enabled;
    }
    showTxButton(on);
}

void TxPanel::onTxToggle() {
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.tx_enabled = !state_.tx_enabled;
    }
    refreshFromState();
    // CRITICAL: TX enable is read fresh from AppState by every tick of
    // the engine — see audio_engine.cpp processTick(). We DO NOT need
    // to teardown/rebuild the DSP chain just because the user clicked
    // the TX button. Emitting `configChanged()` here would do exactly
    // that, briefly nulling out opus_enc_/ldpc_enc_/etc. and causing
    // processTX to skip on its early-null-guard — which manifested as
    // "click TX, nothing happens for a second or two." Use the lighter
    // uiOnlyChange signal instead.
    emit uiOnlyChange();
}

void TxPanel::refreshStereo() {
    LinkRateInputs in;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        in = linkRateInputs(state_);
    }
    const bool on = in.frame.layered_mode != 0;
    mod_combo_->setEnabled(!on);
    fec_combo_->setEnabled(!on);
    stereo_btn_->setProperty("active", on);
    stereo_btn_->style()->unpolish(stereo_btn_);
    stereo_btn_->style()->polish(stereo_btn_);
    // Not "Stereo: off": a stream of two channels goes out in stereo on one
    // layer as well.
    QString text = "Two layers: off";
    QString why;
    if (on) {
        CarrierLinkConfig cfg;
        LinkRate rate = carrierLinkRate(in, 0, &cfg);
        if (rate.ok) {
            // The engine refuses a mode with less than voice needs in a layer.
            const CarrierLayeredVoice voice = carrierLayeredVoice(cfg, in.frame.layered_mode);
            if (voice.fit != CarrierVoiceFit::Fits) {
                rate.ok = false;
                rate.refusal = voice.why;
            }
        }
        if (rate.ok) {
            text = QString("Stereo: Mid %1 + Side %2 kb/s")
                       .arg(rate.layer_bps[0] / 1000.0, 0, 'f', 1)
                       .arg(rate.layer_bps[1] / 1000.0, 0, 'f', 1);
        } else {
            text = "Stereo: on, but this carrier cannot run it";
            why  = QString::fromStdString(rate.refusal);
        }
    }
    stereo_status_->setText(text);
    stereo_status_->setToolTip(why);
    emit carrierShown();
}

void TxPanel::setStereoMode(uint8_t mode) {
    const bool ok = applyEdit("Stereo", [mode](AppState& s) {
        s.frame.layered_mode = mode;
        if (mode != 0) s.setCarrier1StreamChannels(2);   // a mono stream has no Side
        s.preset_modified = true;
    });
    refreshFromState();
    if (!ok) return;
    emit configChanged();
}

void TxPanel::onModChanged(int idx) {
    if (idx < 0 || idx > 6) return;     // bounds: BPSK..QAM4096
    const bool ok = applyEdit("Modulation", [idx](AppState& s) {
        s.ofdm.modulation = static_cast<Modulation>(idx);
        s.preset_modified = true;
    });
    refreshFromState();
    if (!ok) return;
    emit configChanged();
}

void TxPanel::onFecChanged(int idx) {
    // The combo now has exactly 11 entries (0..10 = the real LDPC rates);
    // the bogus "None" entry was removed since the engine has no uncoded
    // path. idx maps 1:1 to FECRate 0..10.
    if (idx < 0 || idx > 10) return;
    FECRate r = static_cast<FECRate>(idx);
    const bool ok = applyEdit("Code rate", [r](AppState& s) {
        s.frame.fec_rate  = r;
        s.preset_modified = true;
    });
    refreshFromState();
    if (!ok) return;
    emit configChanged();
}

void TxPanel::onFrameProfileChanged() {
    if (updating_) return;
    int k = long_syms_spin_->value();
    if (k == 1) {
        // One step up from automatic lands on the lowest count the plan accepts,
        // not on a value below it.
        OFDMParams o;
        FrameParams f;
        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            o = state_.ofdm;
            f = state_.frame;
        }
        const unsigned lo = derivedLongSyms(o, f);
        if (f.profile_long_syms == 0 && lo >= 2) k = static_cast<int>(lo);
    }
    const bool ok = applyEdit("Preamble", [k](AppState& s) {
        s.frame.profile_long_syms = static_cast<uint8_t>(k);
        s.preset_modified = true;
    });
    refreshFromState();
    if (!ok) return;
    emit configChanged();
}

void TxPanel::onPreamblesChanged() {
    if (updating_) return;
    const auto how = static_cast<AirPreambles>(preambles_combo_->currentData().toInt());
    const bool ok = applyEdit("Preambles", [how](AppState& s) {
        s.frame.preambles = how;
        s.preset_modified = true;
    });
    refreshFromState();
    if (!ok) return;
    emit configChanged();
}

void TxPanel::onCpChanged(int idx) {
    if (idx < 0 || idx > 3) return;     // CP_1_4 .. CP_1_32
    const bool ok = applyEdit("Cyclic prefix", [idx](AppState& s) {
        s.ofdm.cyclic_prefix = static_cast<CyclicPrefix>(idx);
        s.preset_modified = true;
    });
    refreshFromState();
    if (!ok) return;
    emit configChanged();
}

void TxPanel::onFftSizeChanged(int idx) {
    static const int fft_vals[] = {64,128,256,512,1024,2048,4096,8192,16384};
    if (idx < 0 || idx >= static_cast<int>(sizeof(fft_vals) / sizeof(fft_vals[0]))) return;
    const int fft = fft_vals[idx];
    const bool ok = applyEdit("FFT size", [fft](AppState& s) {
        s.ofdm.fft_size = static_cast<uint16_t>(fft);
        s.preset_modified = true;
    });
    // Refresh panel-internal derived state (preset "*" modified marker, etc.)
    // before notifying the engine — every other modcod slot does this, but
    // onFftSizeChanged omitted it, leaving the panel's own state stale.
    refreshFromState();
    if (!ok) return;
    emit configChanged();
}

void TxPanel::onSampleRateChanged(int idx) {
    if (idx < 0 || idx >= sr_combo_->count()) return;
    uint32_t new_sr = sr_combo_->itemData(idx).toUInt();
    if (new_sr == 0) {
        // The Automatic entry: only the flag changes. modem.sample_rate and
        // ofdm.sample_rate stay as they are (they are the rate in force).
        const bool ok = applyEdit("Sample rate", [](AppState& s) {
            s.device_rate_automatic = true;
            s.preset_modified = true;
        });
        refreshFromState();
        if (!ok) return;
        emit configChanged();
        return;
    }
    bool adjusted = false;
    bool plan_refused = false;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        plan_refused = state_.plan1.has_value() && state_.modem.sample_rate != new_sr;
    }
    if (plan_refused) {
        // Carrier 1's numerology was derived from its plan at the device rate
        // in force; a different device rate would leave it stale.
        emit editRejected(QString("Sample rate not changed: carrier 1 follows a "
                                  "band plan from the configuration file, whose "
                                  "numerology is derived at the device rate; "
                                  "change the device rate in the file."));
        refreshFromState();
        return;
    }
    const bool ok = applyEdit("Sample rate", [new_sr, &adjusted](AppState& s) {
        s.device_rate_automatic = false;
        s.ofdm.sample_rate  = new_sr;
        s.modem.sample_rate = new_sr;
        // If the existing center freq + BW would no longer fit under the new
        // Nyquist, move them so the new rate has a valid band. The status bar
        // says so (editNote below); the widgets show the moved values.
        const float nyq = static_cast<float>(new_sr) * 0.5f;
        if (s.modem.signal_bw <= 0.f || s.modem.signal_bw > nyq) {
            // The automatic bandwidth at the (possibly re-centered) center,
            // the same rule everywhere else.
            if (!(s.modem.center_freq > 0.f && s.modem.center_freq < nyq))
                s.modem.center_freq = nyq * 0.5f;
            s.modem.signal_bw = autoSignalBandwidthHz(new_sr, s.modem.center_freq);
            adjusted = true;
        }
        const float half_bw = s.modem.signal_bw * 0.5f;
        if (s.modem.center_freq < half_bw) {
            s.modem.center_freq = half_bw;
            adjusted = true;
        }
        if (s.modem.center_freq + half_bw > nyq) {
            s.modem.center_freq = nyq - half_bw;
            adjusted = true;
        }
        // The band the carriers occupy can be wider than the bandwidth (the
        // allocation keeps a minimum carrier count, which spans more at a
        // higher rate), so the center is placed where that band fits: the
        // same repair the loader makes, reported to the user the same way.
        std::vector<std::string> repairs;
        validateParams(s.ofdm, s.frame, s.modem, "", repairs, s.plan1.has_value());
        if (!repairs.empty()) adjusted = true;
        s.preset_modified = true;
    });
    if (ok) {
        // The spectrum display derives its whole frequency mapping (axis,
        // band overlay, hover readout, FCC limits, drag-to-tune clamps) from
        // SpectrumData::sample_rate, and initFreqs is its only writer. The
        // analyzer runs at the OFDM rate (the rate of the carrier's own
        // signal), so that is the rate the axis takes.
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.spectrum.initFreqs(static_cast<float>(state_.ofdm.sample_rate));
    }
    if (ok && adjusted)
        emit editNote(QString("Sample rate %1: Fc and BW moved to fit under "
                              "the new Nyquist limit").arg(srLabel(new_sr)));
    refreshFromState();        // re-bound the sliders/spinboxes
    if (!ok) return;
    emit configChanged();
}

void TxPanel::onGainChanged(int val) {
    // No state lock needed — these are atomic float/scalar writes only the
    // GUI thread mutates, and reads from the audio thread are racy but benign
    // (gain change is rate-limited by the slider).
    float db = val * 0.1f;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.tx_gain_db = db;
    }
    gain_label_->setText(QString("%1 dB").arg(db, 0, 'f', 1));
}

void TxPanel::onFreqChanged(int hz) {
    if (updating_) return;

    // Mirror slider ↔ spinbox without recursion
    if (sender() == freq_slider_ && freq_spin_->value() != hz) {
        freq_spin_->blockSignals(true);
        freq_spin_->setValue(hz);
        freq_spin_->blockSignals(false);
    } else if (sender() == freq_spin_ && freq_slider_->value() != hz) {
        freq_slider_->blockSignals(true);
        freq_slider_->setValue(hz);
        freq_slider_->blockSignals(false);
    }

    // Apply Nyquist + BW clamp if "Auto-clamp" is on
    int bw = bw_spin_->value();
    int nyq;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        nyq = static_cast<int>(deviceRateOf(state_) / 2);
    }
    QString moved_note;
    if (center_in_band_->isChecked()) {
        int half_bw = bw / 2;
        if (hz < half_bw) hz = half_bw;
        if (hz + half_bw > nyq) hz = nyq - half_bw;
        if (hz != freq_spin_->value()) {
            const int asked = freq_spin_->value();
            freq_spin_->blockSignals(true);
            freq_slider_->blockSignals(true);
            freq_spin_->setValue(hz);
            freq_slider_->setValue(hz);
            freq_spin_->blockSignals(false);
            freq_slider_->blockSignals(false);
            moved_note = QString("Center frequency %1 Hz moved to %2 Hz to keep "
                                 "the band inside 0 to %3 Hz (Auto-clamp is on)")
                             .arg(asked).arg(hz).arg(nyq);
        }
    }

    if (!applyEdit("Center frequency", [hz](AppState& s) {
            s.modem.center_freq = static_cast<float>(hz);
            s.preset_modified = true;
        })) {
        refreshFromState();     // widgets back to the last valid value
        return;
    }
    freq_label_->setText(QString("%1 kHz").arg(hz / 1000.f, 0, 'f', 2));
    refreshBandLabel();
    if (!moved_note.isEmpty()) emit editNote(moved_note);
    emit configChanged();
}

void TxPanel::onBandwidthChanged(int hz) {
    if (updating_) return;

    if (sender() == bw_slider_ && bw_spin_->value() != hz) {
        bw_spin_->blockSignals(true);
        bw_spin_->setValue(hz);
        bw_spin_->blockSignals(false);
    } else if (sender() == bw_spin_ && bw_slider_->value() != hz) {
        bw_slider_->blockSignals(true);
        bw_slider_->setValue(hz);
        bw_slider_->blockSignals(false);
    }

    int nyq;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        nyq = static_cast<int>(deviceRateOf(state_) / 2);
    }

    // If auto-clamp is on, slide Fc to keep the band inside Nyquist when
    // BW grows. Otherwise show the warning and let the user fix it.
    int fc = freq_spin_->value();
    QString moved_note;
    if (center_in_band_->isChecked()) {
        int half_bw = hz / 2;
        if (fc - half_bw < 0)    fc = half_bw;
        if (fc + half_bw > nyq)  fc = nyq - half_bw;
        if (fc != freq_spin_->value()) {
            const int was = freq_spin_->value();
            freq_spin_->blockSignals(true);
            freq_slider_->blockSignals(true);
            freq_spin_->setValue(fc);
            freq_slider_->setValue(fc);
            freq_spin_->blockSignals(false);
            freq_slider_->blockSignals(false);
            moved_note = QString("Center frequency moved from %1 Hz to %2 Hz so the "
                                 "wider band stays inside 0 to %3 Hz (Auto-clamp is on)")
                             .arg(was).arg(fc).arg(nyq);
        }
    }

    if (!applyEdit("Bandwidth", [hz, fc](AppState& s) {
            s.modem.signal_bw   = static_cast<float>(hz);
            s.modem.center_freq = static_cast<float>(fc);
            s.preset_modified   = true;
        })) {
        refreshFromState();     // widgets back to the last valid value
        return;
    }
    freq_label_->setText(QString("%1 kHz").arg(fc / 1000.f, 0, 'f', 2));
    refreshBandLabel();
    if (!moved_note.isEmpty()) emit editNote(moved_note);
    emit configChanged();
}

void TxPanel::onCenterInBandToggled(bool /*on*/) {
    // Re-run the clamp logic immediately if auto-clamp was just enabled.
    onFreqChanged(freq_spin_->value());
}

void TxPanel::onAutoBandwidth() {
    // Snap BW to the automatic bandwidth at the current Fc
    // (autoSignalBandwidthHz), the same resolution refreshFromState()
    // applies to a stored "auto".
    uint32_t device_rate;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        device_rate = deviceRateOf(state_);
    }
    const int hz = autoBandwidthHz(device_rate, static_cast<float>(freq_spin_->value()));
    if (hz <= 0) return;
    // Apply via the normal change path (spinbox range, auto-clamp, engine).
    bw_spin_->setValue(hz);
}

void TxPanel::setAvailableSampleRates(const std::vector<uint32_t>& reported, bool hardware) {
    // Only rates the edit check admits are offered, so every entry of the list
    // can be chosen: a rate such as 44100 that the devices list but the modem
    // does not run at stays out (Automatic then opens another rate and the
    // audio system resamples). A pair that lists nothing the modem runs at
    // gets the standard list in loopback; with hardware audio (Windows) the
    // list is what the pair opens in exclusive mode, so an empty one offers
    // Automatic only: no explicit rate can open.
    std::vector<uint32_t> rates;
    for (uint32_t r : reported)
        if (isSupportedSampleRate(r)) rates.push_back(r);
    // Rebuild the SR combo with the supplied rates, preserving the currently
    // selected rate if it's in the new list. Fall back to defaults when the
    // input is empty (e.g., no HW audio context).
    // The rate to preserve is the one AppState (and so the engine) runs at,
    // not whatever the combo happens to show.
    uint32_t prev;
    bool     is_auto;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        prev = deviceRateOf(state_);
        is_auto = state_.device_rate_automatic;
    }
    // The list a device pair reports is the rates it shares, so its top
    // entry is what Automatic resolves to. Without a list (loopback, a
    // device that reports nothing, or devices that share no rate, where
    // Automatic takes the higher of the two) it is unknown and the entry
    // says nothing.
    auto_rate_hint_ = 0;
    auto_rate_note_.clear();
    device_rates_   = rates;
    hardware_rates_ = hardware;
    for (uint32_t r : rates) auto_rate_hint_ = std::max(auto_rate_hint_, r);
    sr_combo_->blockSignals(true);
    sr_combo_->clear();
    sr_combo_->addItem(automaticLabel(auto_rate_hint_), QVariant::fromValue(0u));
    sr_combo_->setItemData(0, automaticTip(auto_rate_note_), Qt::ToolTipRole);
    if (rates.empty()) {
        if (!hardware) {
            for (uint32_t r : {48000u, 96000u, 192000u, 384000u, 768000u}) {
                sr_combo_->addItem(srLabel(r),
                                    QVariant::fromValue(r));
            }
        }
    } else {
        for (uint32_t r : rates) {
            sr_combo_->addItem(srLabel(r),
                                QVariant::fromValue(r));
        }
    }
    // Try to restore the previous selection. If the new device cannot do
    // the rate the engine is actually running at, do NOT quietly fall to
    // index 0: that leaves the combo showing one rate while AppState and
    // the engine run another, with no warning. Append the running rate,
    // flagged, and select it — the same escape hatch refreshFromState()
    // uses — so the mismatch is visible and the user chooses.
    int restore = -1;
    if (is_auto) {
        restore = 0;
    } else {
        for (int i = 1; i < sr_combo_->count(); ++i) {
            if (sr_combo_->itemData(i).toUInt() == prev) { restore = i; break; }
        }
    }
    bool unsupported = false;
    if (restore < 0 && prev > 0) {
        sr_combo_->addItem(QString("%1  (device does not report support)")
                               .arg(srLabel(prev)),
                           QVariant::fromValue(prev));
        restore = sr_combo_->count() - 1;
        unsupported = true;
    }
    sr_combo_->setCurrentIndex(restore < 0 ? 0 : restore);
    sr_combo_->blockSignals(false);
    sr_combo_->setToolTip(unsupported
        ? QString("The selected device does not report %1 among its "
                  "native rates. The engine is still configured for it, "
                  "pick a listed rate to switch.").arg(srLabel(prev))
        : QString::fromLatin1(kSampleRateTip));
}

void TxPanel::setAutomaticRate(uint32_t rate, const QString& resample_note) {
    auto_rate_hint_ = rate;
    auto_rate_note_ = resample_note;
    // Entry 0 is always Automatic (data 0). Changing its text and tooltip
    // raises no currentIndexChanged, so nothing is applied or emitted.
    if (sr_combo_->count() > 0 && sr_combo_->itemData(0).toUInt() == 0u) {
        sr_combo_->setItemText(0, automaticLabel(rate));
        sr_combo_->setItemData(0, automaticTip(resample_note), Qt::ToolTipRole);
    }
}

namespace {

// A preset is a complete carrier: device rate needed, OFDM rate, FFT size,
// prefix, pilot spacing, center, and width. The OFDM rate divides 192000
// (and 48000 where the channel fits there), the carrier spacing is between
// 40 and 100 Hz, and the band lies between 0.3 and 98.9 kHz. The two that end
// at 98.7 and 98.9 keep their skirts inside the FCC's 99 kHz: about 0.05 % of
// their power and less lies past it. The lower one starts 1.3 kHz above the place of the stereo
// pilot, so a radio that looks for the pilot does not find one.
struct ChannelPreset {
    uint32_t     device_rate;   ///< the lowest common rate that holds the band
    uint32_t     ofdm_rate;
    uint16_t     fft_size;
    CyclicPrefix prefix;
    uint8_t      pilot_spacing;
    float        fc_hz;
    float        bw_hz;
};
const ChannelPreset kChannels[] = {
    { 0,      0,     0,    CyclicPrefix::CP_1_8,  0, 0.f,     0.f },      // Custom
    { 192000, 12000, 128,  CyclicPrefix::CP_1_8,  8, 67000.f, 7500.f },   // SCA 67 narrow
    { 192000, 16000, 256,  CyclicPrefix::CP_1_16, 8, 67000.f, 10000.f },  // SCA 67 wide
    { 192000, 12000, 128,  CyclicPrefix::CP_1_8,  8, 92000.f, 7000.f },   // SCA 92 narrow
    { 192000, 16000, 256,  CyclicPrefix::CP_1_16, 8, 90500.f, 10000.f },  // SCA 90.5 wide
    { 192000, 48000, 512,  CyclicPrefix::CP_1_8,  8, 78250.f, 34500.f },  // SCA Super-Wide
    { 384000, 48000, 512,  CyclicPrefix::CP_1_8,  8, 79950.f, 37800.f },  // SCA FCC limit
    { 384000, 96000, 1024, CyclicPrefix::CP_1_8,  8, 59500.f, 78400.f },  // Mono station
    { 48000,  24000, 256,  CyclicPrefix::CP_1_8,  8, 7650.f,  14700.f },  // L+R Mono
    { 48000,  6000,  128,  CyclicPrefix::CP_1_8,  8, 12000.f, 3000.f },   // HF Narrowband
    { 48000,  48000, 1024, CyclicPrefix::CP_1_8,  8, 12000.f, 23400.f },  // Wide
};
} // namespace

/** "Custom" as soon as the carrier is no longer the channel the list names. */
void TxPanel::syncChannelList() {
    if (channel_applied_ <= 0) return;
    const ChannelPreset& p = kChannels[channel_applied_];
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        const OFDMParams& o = state_.ofdm;
        if (o.sample_rate == p.ofdm_rate && o.fft_size == p.fft_size && o.cyclic_prefix == p.prefix &&
            o.cp_samples == 0 && o.pilot_spacing == p.pilot_spacing &&
            state_.modem.center_freq == p.fc_hz && state_.modem.signal_bw == p.bw_hz)
            return;
    }
    channel_applied_ = 0;
    channel_preset_->blockSignals(true);
    channel_preset_->setCurrentIndex(0);
    channel_preset_->blockSignals(false);
}

void TxPanel::onChannelPresetSelected(int idx) {
    if (updating_) return;

    if (idx <= 0 || idx >= static_cast<int>(sizeof(kChannels)/sizeof(kChannels[0]))) {
        channel_applied_ = 0;
        return; // "Custom" or out-of-range — leave settings as-is
    }
    const ChannelPreset& p = kChannels[idx];

    std::string problem;
    QString note;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        const OFDMParams  o0 = state_.ofdm;
        const FrameParams f0 = state_.frame;
        const ModemConfig m0 = state_.modem;
        const bool modified0 = state_.preset_modified;
        const bool automatic = state_.device_rate_automatic;

        // The band has to lie inside what the device rate can carry.
        const auto holds = [&p](uint32_t rate) {
            const float nyq = 0.5f * static_cast<float>(rate);
            return rate >= p.ofdm_rate && p.fc_hz + 0.5f * p.bw_hz < nyq &&
                   0.5f * p.bw_hz <= 0.98f * (nyq - p.fc_hz);
        };
        // With a device, Automatic decides the rate. Otherwise a rate that is
        // too low is raised, when the device offers the one that is needed.
        const uint32_t have = (automatic && hardware_rates_ && auto_rate_hint_ != 0)
                                  ? auto_rate_hint_
                                  : state_.modem.sample_rate;
        if (!holds(have)) {
            const bool offered = !hardware_rates_ ||
                (!automatic && std::find(device_rates_.begin(), device_rates_.end(),
                                         p.device_rate) != device_rates_.end());
            if (offered) {
                state_.modem.sample_rate = p.device_rate;
            } else {
                problem = "it needs a device rate of " + std::to_string(p.device_rate) +
                          " Hz, and the device rate here is " + std::to_string(have) +
                          " Hz. Choose a device or a sample rate that gives " +
                          std::to_string(p.device_rate) + " Hz, or another channel.";
            }
        }
        if (problem.empty()) {
            state_.ofdm.sample_rate   = p.ofdm_rate;
            state_.ofdm.fft_size      = p.fft_size;
            state_.ofdm.cyclic_prefix = p.prefix;
            state_.ofdm.cp_samples    = 0;
            state_.ofdm.pilot_spacing = p.pilot_spacing;
            state_.ofdm.target_bw_hz  = p.bw_hz;
            state_.modem.center_freq  = p.fc_hz;
            state_.modem.signal_bw    = p.bw_hz;

            // What the Opus voice streams of carrier 1 take of the net rate,
            // as the engine fits them: for each the codec's 6 kb/s, the bytes
            // each packet adds, and 1 % of margin, at its frame length. With
            // no stream in use, the engine's own codec counts as one.
            const auto voice = [](uint32_t frame_ms) {
                const double packet = 6000.0 * frame_ms / 8000.0 + 2.0 + kLinkPacketCrcBytes;
                return packet * 8000.0 / frame_ms * 1.01;
            };
            double one_bps = 0.0, all_bps = 0.0;
            int streams = 0;
            for (size_t i = 0; i < MAX_STREAMS; ++i)
                if (((state_.carrier1StreamMask() >> i) & 1u) != 0) {
                    const double v = voice(std::max(1u, state_.stream_configs[i].frame_ms));
                    one_bps = std::max(one_bps, v);
                    all_bps += v;
                    ++streams;
                }
            if (streams == 0) {
                one_bps = all_bps = voice(20);
                streams = 1;
            }

            // The mode stays, unless it cannot carry that here: then the mode
            // with the lowest net rate that can.
            LinkRate now = carrierLinkRate(linkRateInputs(state_), 0);
            // Stereo stays only where the channel has room for both layers.
            bool stereo_off = false;
            if (state_.frame.layered_mode != 0 &&
                (!now.ok || now.layer_bps[0] < kCarrierLayerVoiceBitsPerS ||
                 now.layer_bps[1] < kCarrierLayerVoiceBitsPerS)) {
                state_.frame.layered_mode = 0;
                stereo_off = true;
                now = carrierLinkRate(linkRateInputs(state_), 0);
            }
            if (state_.frame.layered_mode == 0 && (!now.ok || now.net_bps < all_bps)) {
                const Modulation mod0  = state_.ofdm.modulation;
                const FECRate    rate0 = state_.frame.fec_rate;
                const auto lowest = [this](double need) {
                    const LinkMode* best = nullptr;
                    double best_bps = 0.0;
                    for (size_t i = 0; i < kLinkModeStandardCount; ++i) {
                        const LinkMode* m = linkMode(static_cast<uint8_t>(i));
                        if (!m) continue;
                        state_.ofdm.modulation = m->mod;
                        state_.frame.fec_rate  = m->rate;
                        const LinkRate r = carrierLinkRate(linkRateInputs(state_), 0);
                        if (r.ok && r.net_bps >= need && (!best || r.net_bps < best_bps)) {
                            best = m;
                            best_bps = r.net_bps;
                        }
                    }
                    return best;
                };
                const LinkMode* best = lowest(all_bps);
                const bool all = best != nullptr;
                // No mode for all: at least one stream has to get through.
                if (!all && (!now.ok || now.net_bps < one_bps)) best = lowest(one_bps);
                state_.ofdm.modulation = best ? best->mod : mod0;
                state_.frame.fec_rate  = best ? best->rate : rate0;
                if (!all) {
                    note = QString("No mode on this channel carries all %1 streams (%2 kb/s with "
                                   "their packets), so audio will be dropped. Turn a stream off "
                                   "or choose a wider channel.")
                               .arg(streams)
                               .arg(all_bps / 1000.0, 0, 'f', 1);
                } else {
                    note = QString("Mode set to %1 %2: %3 (%4 kb/s with %5 packets), more than "
                                   "the mode before carries on this channel.")
                               .arg(QString::fromUtf8(modulationName(best->mod)),
                                    QString::fromUtf8(fecRateName(best->rate)),
                                    streams == 1 ? QString("an Opus voice stream needs 6 kb/s")
                                                 : QString("%1 Opus voice streams need 6 kb/s each")
                                                       .arg(streams))
                               .arg(all_bps / 1000.0, 0, 'f', 1)
                               .arg(streams == 1 ? "its" : "their");
                }
            }
            if (stereo_off)
                note = "Stereo was turned off: this channel has no room for both layers." +
                       (note.isEmpty() ? QString() : " " + note);
            problem = paramEditProblem(o0, f0, m0, state_.plan1.has_value(),
                                       state_.ofdm, state_.frame, state_.modem);
            if (problem.empty()) {
                const LinkRate r = carrierLinkRate(linkRateInputs(state_), 0);
                if (!r.ok) problem = r.refusal;
            }
        }
        if (problem.empty()) {
            state_.preset_modified = true;
            // The analyzer runs at the OFDM rate, so the axis takes it.
            state_.spectrum.initFreqs(static_cast<float>(state_.ofdm.sample_rate));
        } else {
            state_.ofdm  = o0;
            state_.frame = f0;
            state_.modem = m0;
            state_.preset_modified = modified0;
        }
    }
    if (!problem.empty()) {
        // The list goes back to what it showed: nothing has changed.
        channel_preset_->blockSignals(true);
        channel_preset_->setCurrentIndex(channel_applied_);
        channel_preset_->blockSignals(false);
        emit editRejected(QString("Channel not changed: %1")
                              .arg(QString::fromStdString(problem)));
        refreshFromState();
        return;
    }
    channel_applied_ = idx;
    refreshFromState();
    if (!note.isEmpty()) emit editNote(note);
    emit configChanged();
}

} // namespace gw
