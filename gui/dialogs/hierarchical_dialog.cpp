/**
 * @file hierarchical_dialog.cpp
 */
#include "hierarchical_dialog.hpp"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QPushButton>
#include <QGroupBox>
#include <QSignalBlocker>
#include <QScrollArea>
#include <QMessageBox>
#include <algorithm>

namespace gw {

HierarchicalDialog::HierarchicalDialog(const AudioEngineConfig& cfg,
                                        QWidget* parent)
    : QDialog(parent), cfg_(cfg)
{
    setWindowTitle("Hierarchical Modulation");
    // Small enough for a 768-px-class laptop at 125 % DPI; the content
    // scrolls, the Apply/Cancel row stays pinned (the old 720-px minimum
    // pushed the buttons off-screen on a modal dialog).
    setMinimumSize(560, 460);
    resize(640, 680);
    buildUi();

    // Initial population from cfg_. Block signals so the populating setters
    // don't fire the slots (which re-derive cfg_.hier from half-seeded
    // controls — e.g. landing on Custom before the custom base/HP are set,
    // corrupting the loaded split).
    {
        const QSignalBlocker b1(enable_cb_), b2(mode_combo_), b3(alpha_spin_),
                             b4(custom_base_combo_), b5(custom_hp_spin_);
        enable_cb_->setChecked(cfg_.hier.enabled);
        int mode_idx = static_cast<int>(cfg_.hier.mode);
        // The combo packs the enum value as itemData; locate by data.
        for (int i = 0; i < mode_combo_->count(); ++i) {
            if (mode_combo_->itemData(i).toInt() == mode_idx) {
                mode_combo_->setCurrentIndex(i);
                break;
            }
        }
        alpha_spin_->setValue(cfg_.hier.alpha);

        // Seed the Custom controls from cfg_ so opening a saved Custom config
        // shows the right base modulation + HP split (previously they kept
        // their build defaults, so a Custom config silently reverted).
        int total = static_cast<int>(cfg_.hier.hp_bits) + cfg_.hier.lp_bits;
        if (total > 0) {
            for (int i = 0; i < custom_base_combo_->count(); ++i) {
                auto m = static_cast<Modulation>(custom_base_combo_->itemData(i).toInt());
                if (static_cast<int>(bitsPerSymbol(m)) == total) {
                    custom_base_combo_->setCurrentIndex(i);
                    break;
                }
            }
            custom_hp_spin_->setRange(1, std::max(1, total - 1));
            if (cfg_.hier.hp_bits > 0)
                custom_hp_spin_->setValue(cfg_.hier.hp_bits);
        }
    }
    bool custom = (cfg_.hier.mode == HierarchicalMode::Custom);
    custom_base_combo_->setEnabled(custom);
    custom_hp_spin_->setEnabled(custom);
    // A Custom config that arrives with no split (hp = lp = 0) would show
    // the controls' defaults while holding zeros; take the split the
    // controls display, as selecting Custom does.
    if (custom && cfg_.hier.hp_bits == 0 && cfg_.hier.lp_bits == 0)
        syncCustomSplit();
    refreshLabels();
}

void HierarchicalDialog::buildUi() {
    // Content lives on a scrollable page; only the button row is pinned.
    auto* outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    auto* page = new QWidget;
    auto* root = new QVBoxLayout(page);

    enable_cb_ = new QCheckBox("Enable hierarchical modulation");
    enable_cb_->setToolTip(
        "Master toggle. When OFF, the TX uses a uniform constellation "
        "and the entire payload rides a single protection layer (no "
        "graceful degradation). When ON, the constellation splits into "
        "HP and LP layers per the Mode setting below.");
    root->addWidget(enable_cb_);
    connect(enable_cb_, &QCheckBox::toggled,
            this, &HierarchicalDialog::onEnabledToggled);

    // ---- Mode selector ----
    auto* mode_group = new QGroupBox("Mode");
    auto* mode_layout = new QGridLayout(mode_group);
    mode_layout->addWidget(new QLabel("Constellation:"), 0, 0);
    mode_combo_ = new QComboBox;
    mode_combo_->setToolTip(
        "HP/LP layer pairing. Named presets use specific QAM "
        "constellations; Custom lets you set any base modulation and "
        "HP-bit count. Higher-order base = more total throughput; "
        "smaller HP-bit count = more robust HP layer.");
    auto add_mode = [&](HierarchicalMode m) {
        mode_combo_->addItem(QString::fromUtf8(hierarchicalModeName(m)),
                              static_cast<int>(m));
    };
    add_mode(HierarchicalMode::None);
    add_mode(HierarchicalMode::QPSK_QAM16);
    add_mode(HierarchicalMode::QPSK_QAM64);
    add_mode(HierarchicalMode::QAM16_QAM64);
    add_mode(HierarchicalMode::QPSK_QAM256);
    add_mode(HierarchicalMode::QAM16_QAM256);
    add_mode(HierarchicalMode::QAM64_QAM256);
    add_mode(HierarchicalMode::QPSK_QAM1024);
    add_mode(HierarchicalMode::QAM16_QAM1024);
    add_mode(HierarchicalMode::QAM64_QAM1024);
    add_mode(HierarchicalMode::QAM256_QAM1024);
    add_mode(HierarchicalMode::QPSK_QAM4096);
    add_mode(HierarchicalMode::QAM16_QAM4096);
    add_mode(HierarchicalMode::QAM64_QAM4096);
    add_mode(HierarchicalMode::QAM256_QAM4096);
    add_mode(HierarchicalMode::QAM1024_QAM4096);
    add_mode(HierarchicalMode::Custom);
    mode_layout->addWidget(mode_combo_, 0, 1);
    connect(mode_combo_,
            static_cast<void(QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
            this, &HierarchicalDialog::onModeChanged);

    // ---- Custom-mode controls (visible only when Mode = Custom) ----
    mode_layout->addWidget(new QLabel("Custom base:"), 1, 0);
    custom_base_combo_ = new QComboBox;
    custom_base_combo_->setToolTip(
        "Base modulation for Custom mode. The HP+LP bit count must "
        "equal this modulation's bits-per-symbol.");
    custom_base_combo_->addItem("16-QAM (4 bps)",   static_cast<int>(Modulation::QAM16));
    custom_base_combo_->addItem("64-QAM (6 bps)",   static_cast<int>(Modulation::QAM64));
    custom_base_combo_->addItem("256-QAM (8 bps)",  static_cast<int>(Modulation::QAM256));
    custom_base_combo_->addItem("1024-QAM (10 bps)", static_cast<int>(Modulation::QAM1024));
    custom_base_combo_->addItem("4096-QAM (12 bps)", static_cast<int>(Modulation::QAM4096));
    mode_layout->addWidget(custom_base_combo_, 1, 1);
    connect(custom_base_combo_,
            static_cast<void(QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
            this, &HierarchicalDialog::onCustomBaseChanged);

    mode_layout->addWidget(new QLabel("Custom HP bits:"), 2, 0);
    custom_hp_spin_ = new QSpinBox;
    custom_hp_spin_->setRange(1, 11);
    custom_hp_spin_->setValue(cfg_.hier.hp_bits > 0 ? cfg_.hier.hp_bits : 2);
    custom_hp_spin_->setToolTip(
        "Number of constellation bits assigned to the HP (robust) layer. "
        "LP gets the remaining bits. HP bits = 1 gives strongest "
        "graceful-degradation (large HP/LP threshold gap); HP bits = "
        "total-1 gives minimal hierarchy (LP is just one bit).");
    mode_layout->addWidget(custom_hp_spin_, 2, 1);
    connect(custom_hp_spin_,
            static_cast<void(QSpinBox::*)(int)>(&QSpinBox::valueChanged),
            this, &HierarchicalDialog::onCustomHpChanged);

    root->addWidget(mode_group);

    // ---- Alpha: the HP cluster spacing factor (NOT the realised
    //      HP/LP distance ratio — hierRealizedAlpha() computes that) ----
    auto* alpha_group = new QGroupBox("Alpha (HP cluster spacing)");
    auto* alpha_layout = new QHBoxLayout(alpha_group);
    alpha_spin_ = new QDoubleSpinBox;
    alpha_spin_->setRange(1.0, 4.0);
    alpha_spin_->setSingleStep(0.1);
    alpha_spin_->setDecimals(2);
    alpha_spin_->setValue(cfg_.hier.alpha);
    alpha_spin_->setToolTip(
        "α scales the spacing between HP clusters; it is NOT the "
        "HP/LP distance ratio itself. On an axis carrying M_lp LP levels "
        "the realised ratio is (α−1)·M_lp + 1, shown "
        "live next to the spinbox.\n"
        "α=1.0: uniform QAM, no hierarchy benefit.\n"
        "Larger α pushes the HP clusters apart: the HP layer "
        "decodes at a lower SNR, the LP layer needs a higher one.");
    alpha_layout->addWidget(alpha_spin_);
    // The number the DVB-T literature calls alpha is the realised distance
    // ratio, which the configured alpha equals only for one particular LP
    // split. Show both so they cannot be confused.
    alpha_realized_ = new QLabel;
    alpha_realized_->setObjectName("valueLabel");
    alpha_layout->addWidget(alpha_realized_);
    alpha_layout->addStretch();
    connect(alpha_spin_,
            static_cast<void(QDoubleSpinBox::*)(double)>(&QDoubleSpinBox::valueChanged),
            this, &HierarchicalDialog::onAlphaChanged);
    root->addWidget(alpha_group);

    // ---- Visual signal-flow diagram (lives inside the dialog so the
    //      user can SEE M/S splitting, HP/LP layering, and how α
    //      reshapes the constellation as they tweak it) ----
    flow_widget_ = new HierFlowWidget;
    flow_widget_->setMinimumHeight(220);
    root->addWidget(flow_widget_);

    // ---- Info label (resolved HP/LP/total) ----
    info_label_ = new QLabel;
    info_label_->setStyleSheet("color:#8E8E93; padding:6px;");
    info_label_->setWordWrap(true);
    root->addWidget(info_label_);

    // ---- Assemble: scrollable page + pinned button row ----
    auto* scroll = new QScrollArea;
    scroll->setWidget(page);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    outer->addWidget(scroll, 1);

    auto* button_row = new QHBoxLayout;
    button_row->setContentsMargins(12, 8, 12, 12);
    auto* apply_btn = new QPushButton("Apply");
    auto* cancel_btn = new QPushButton("Cancel");
    button_row->addStretch();
    button_row->addWidget(cancel_btn);
    button_row->addWidget(apply_btn);
    outer->addLayout(button_row);
    connect(apply_btn,  &QPushButton::clicked,
            this, &HierarchicalDialog::onApply);
    connect(cancel_btn, &QPushButton::clicked, this, &QDialog::reject);
}

void HierarchicalDialog::onEnabledToggled(bool on) {
    cfg_.hier.enabled = on;
    refreshLabels();
}

void HierarchicalDialog::onModeChanged(int idx) {
    if (idx < 0) return;
    auto mode = static_cast<HierarchicalMode>(mode_combo_->itemData(idx).toInt());
    cfg_.hier.mode = mode;
    bool custom = (mode == HierarchicalMode::Custom);
    custom_base_combo_->setEnabled(custom);
    custom_hp_spin_->setEnabled(custom);
    if (custom) {
        // In Custom mode hp_bits/lp_bits ARE the configuration - the mode
        // enum carries nothing. Only the two change handlers used to write
        // them, so a user who selected Custom, accepted the pre-filled base
        // and HP, and pressed Apply stored hp = lp = 0: the mapper reports
        // isEnabled() == false and the TX quietly sends uniform modulation
        // while the button says otherwise. Derive them from the values the
        // controls are showing.
        syncCustomSplit();
    }
    refreshLabels();
}

void HierarchicalDialog::syncCustomSplit() {
    const auto mod =
        static_cast<Modulation>(custom_base_combo_->currentData().toInt());
    const int total = static_cast<int>(bitsPerSymbol(mod));
    custom_hp_spin_->setRange(1, std::max(1, total - 1));
    const int hp =
        std::clamp(custom_hp_spin_->value(), 1, std::max(1, total - 1));
    cfg_.hier.hp_bits = static_cast<uint8_t>(hp);
    cfg_.hier.lp_bits = static_cast<uint8_t>(std::max(0, total - hp));
}

void HierarchicalDialog::onAlphaChanged(double v) {
    cfg_.hier.alpha = static_cast<float>(v);
    refreshLabels();
}

void HierarchicalDialog::onCustomBaseChanged(int /*idx*/) {
    const auto mod =
        static_cast<Modulation>(custom_base_combo_->currentData().toInt());
    const int total = static_cast<int>(bitsPerSymbol(mod));
    // Clamp the HP spinner's value into the new base's range before deriving
    // the split, so the mapper never sees hp + lp != base bps.
    if (custom_hp_spin_->value() > total - 1) {
        const QSignalBlocker b(custom_hp_spin_);
        custom_hp_spin_->setValue(std::max(1, total - 1));
    }
    syncCustomSplit();
    refreshLabels();
}

void HierarchicalDialog::onCustomHpChanged(int /*v*/) {
    // syncCustomSplit() clamps to [1, total-1] and keeps the invariant
    // hp_bits + lp_bits == base bps.
    syncCustomSplit();
    refreshLabels();
}

void HierarchicalDialog::onApply() {
    // An enabled configuration that resolves to a zero-bit layer is not
    // hierarchical: HierarchicalMapper::isEnabled() would be false and the
    // TX would send uniform modulation while the TX button, the status bar
    // and the Link Budget reported hierarchy active. Refuse it here instead
    // of storing it.
    if (const char* why = hierConfigError(cfg_.hier)) {
        QMessageBox::warning(
            this, "Hierarchical configuration rejected",
            QString("This configuration cannot be transmitted: %1.\n\n"
                    "HP = %2 bps, LP = %3 bps, alpha = %4.")
                .arg(QString::fromLatin1(why))
                .arg(cfg_.hier.effectiveHP())
                .arg(cfg_.hier.effectiveLP())
                .arg(cfg_.hier.alpha, 0, 'f', 2));
        return;
    }
    accept();
}

void HierarchicalDialog::refreshLabels() {
    uint8_t hp = cfg_.hier.effectiveHP();
    uint8_t lp = cfg_.hier.effectiveLP();
    uint8_t total = hp + lp;
    bool symmetric = (hp == lp) && hp > 0;
    QString info;
    if (!cfg_.hier.enabled) {
        info = "Disabled — uniform modulation, single protection layer.";
    } else {
        info = QString("HP = %1 bps (%2)   ·   LP = %3 bps (%4)   ·   "
                       "Total = %5 bps (%6)   ·   α = %7")
                   .arg(hp).arg(QString::fromUtf8(hierLayerName(hp)))
                   .arg(lp).arg(QString::fromUtf8(hierLayerName(lp)))
                   .arg(total).arg(QString::fromUtf8(hierLayerName(total)))
                   .arg(cfg_.hier.alpha, 0, 'f', 2);
        if (symmetric) {
            info += "\nSymmetric split → M/S parallel chain (stream 0 ⇒ Mid/HP, "
                    "stream 1 ⇒ Side/LP). Graceful stereo→mono degradation "
                    "with LDPC-LLR-confidence crossfade enabled.";
        } else {
            info += "\nAsymmetric split → single-codeword bit-split mode. "
                    "HP and LP share one codeword; LP doesn't get its own "
                    "predictive recovery on failure.";
        }
    }
    info_label_->setText(info);
    if (alpha_realized_) {
        const bool split_ok = (hp > 0 && lp > 0);
        alpha_realized_->setText(
            split_ok
                ? QString("realised HP/LP distance ratio: %1")
                      .arg(hierRealizedAlpha(cfg_.hier), 0, 'f', 2)
                : QStringLiteral("realised HP/LP distance ratio: —"));
    }
    if (flow_widget_) flow_widget_->setConfig(cfg_.hier);
}

} // namespace gw
