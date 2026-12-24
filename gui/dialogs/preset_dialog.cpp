/**
 * @file preset_dialog.cpp
 */
#include "preset_dialog.hpp"
#include "../panels/param_edit.hpp"
#include "../../include/link_rate.hpp"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QPushButton>
#include <QLabel>
#include <QFrame>
#include <cmath>

namespace gw {

static const char* modName(Modulation m) {
    switch (m) {
        case Modulation::BPSK:    return "BPSK";
        case Modulation::QPSK:    return "QPSK";
        case Modulation::QAM16:   return "QAM-16";
        case Modulation::QAM64:   return "QAM-64";
        case Modulation::QAM256:  return "QAM-256";
        case Modulation::QAM1024: return "QAM-1024";
        case Modulation::QAM4096: return "QAM-4096";
        default: return "?";
    }
}
static const char* fecName(FECRate r) {
    switch (r) {
        case FECRate::Rate_1_4: return "1/4"; case FECRate::Rate_1_3: return "1/3";
        case FECRate::Rate_2_5: return "2/5"; case FECRate::Rate_1_2: return "1/2";
        case FECRate::Rate_3_5: return "3/5"; case FECRate::Rate_2_3: return "2/3";
        case FECRate::Rate_3_4: return "3/4"; case FECRate::Rate_4_5: return "4/5";
        case FECRate::Rate_5_6: return "5/6"; case FECRate::Rate_8_9: return "8/9";
        case FECRate::Rate_9_10: return "9/10"; case FECRate::None: return "None";
        default: return "?";
    }
}

PresetDialog::PresetDialog(AppState& state, QWidget* parent)
    : QDialog(parent), state_(state)
{
    setWindowTitle("Preset Manager");
    setMinimumSize(640, 500);
    buildUi();
    refreshTable();
}

void PresetDialog::buildUi() {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(16, 16, 16, 16);
    root->setSpacing(10);

    auto* hint = new QLabel("Click to select  ·  Double-click to load  ·  Use controls below to save or rename");
    hint->setObjectName("sectionTitle");
    root->addWidget(hint);

    // Table
    table_ = new QTableWidget(static_cast<int>(NUM_PRESETS), 5, this);
    table_->setHorizontalHeaderLabels({"#", "Name", "Mod", "FEC", "Net rate"});
    table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Fixed);
    table_->setColumnWidth(0, 28);
    table_->setColumnWidth(2, 72);
    table_->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
    table_->setColumnWidth(4, 90);
    table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    table_->setSelectionMode(QAbstractItemView::SingleSelection);
    table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table_->verticalHeader()->hide();
    table_->setShowGrid(false);
    table_->setAlternatingRowColors(false);
    table_->setStyleSheet(
        "QTableWidget { border:1px solid #1C1C24; border-radius:8px;"
        "  background:#101014; gridline-color:transparent; }"
        "QTableWidget::item { padding:6px 8px; color:#8E8E93; border:none; }"
        "QTableWidget::item:selected { background:#003366; color:#F2F2F7; }"
        "QHeaderView::section { background:#14141A; color:#48484E;"
        "  font-size:10px; font-weight:600; letter-spacing:0.06em;"
        "  border:none; border-bottom:1px solid #1C1C24; padding:5px 8px; }"
    );
    root->addWidget(table_);

    // Why a preset was not loaded (a kept pin the preset's modes would break).
    note_ = new QLabel;
    note_->setWordWrap(true);
    note_->setStyleSheet("color:#FF453A;");
    note_->hide();
    root->addWidget(note_);

    connect(table_, &QTableWidget::cellDoubleClicked,
            this,   &PresetDialog::onRowDoubleClicked);
    connect(table_->selectionModel(), &QItemSelectionModel::selectionChanged,
            this, &PresetDialog::onSelectionChanged);

    // Divider
    auto* sep = new QFrame;
    sep->setFrameShape(QFrame::HLine);
    sep->setStyleSheet("background:#1C1C28;max-height:1px;border:none;");
    root->addWidget(sep);

    // Controls row
    auto* ctrl = new QHBoxLayout;
    ctrl->setSpacing(8);

    auto* slot_lbl = new QLabel("Slot:");
    slot_spin_ = new QSpinBox;
    slot_spin_->setRange(1, static_cast<int>(NUM_PRESETS));   // as the table counts
    slot_spin_->setValue(kCustomPresetSlot + 1);
    slot_spin_->setFixedWidth(52);

    auto* name_lbl = new QLabel("Name:");
    name_edit_ = new QLineEdit;
    name_edit_->setPlaceholderText("Preset name…");
    // A preset holds 63 bytes of UTF-8, not 63 letters.
    connect(name_edit_, &QLineEdit::textChanged, this, [this](const QString& text) {
        QString cut = text;
        while (cut.toUtf8().size() > 63)
            cut.chop(cut.size() > 1 && cut.at(cut.size() - 1).isLowSurrogate() ? 2 : 1);
        if (cut != text) name_edit_->setText(cut);
    });

    auto* save_btn   = new QPushButton("Save Here");
    auto* rename_btn = new QPushButton("Rename");
    auto* load_btn   = new QPushButton("Load Selected");
    load_btn->setObjectName("accentBtn");

    for (auto* b : {save_btn, rename_btn, load_btn})
        b->setMinimumHeight(28);

    ctrl->addWidget(slot_lbl);
    ctrl->addWidget(slot_spin_);
    ctrl->addWidget(name_lbl);
    ctrl->addWidget(name_edit_, 1);
    ctrl->addWidget(save_btn);
    ctrl->addWidget(rename_btn);
    ctrl->addStretch();
    ctrl->addWidget(load_btn);
    root->addLayout(ctrl);

    // Close
    auto* close_btn = new QPushButton("Close");
    close_btn->setFixedWidth(100);
    auto* btn_row = new QHBoxLayout;
    btn_row->addStretch();
    btn_row->addWidget(close_btn);
    root->addLayout(btn_row);

    connect(save_btn,   &QPushButton::clicked, this, &PresetDialog::onSave);
    connect(rename_btn, &QPushButton::clicked, this, &PresetDialog::onRename);
    connect(load_btn,   &QPushButton::clicked, this, &PresetDialog::onLoad);
    connect(close_btn,  &QPushButton::clicked, this, &QDialog::accept);
}

void PresetDialog::refreshTable() {
    table_->blockSignals(true);
    for (int i = 0; i < static_cast<int>(NUM_PRESETS); ++i) {
        const auto& p = state_.presets[static_cast<size_t>(i)];
        bool active = (state_.active_preset_slot == i);

        auto mkItem = [&](const QString& text) {
            auto* item = new QTableWidgetItem(text);
            if (active) item->setForeground(QColor(style::C_SIGNAL));
            else if (!p.valid) item->setForeground(QColor(style::TEXT_TERTIARY));
            return item;
        };

        table_->setItem(i, 0, mkItem(QString::number(i + 1)));
        table_->setItem(i, 1, mkItem(p.valid ? p.name : "(empty)"));

        if (p.valid) {
            // A stereo preset replaces the pair with its two layers.
            const bool stereo = p.frame.layered_mode != 0;
            table_->setItem(i, 2, mkItem(stereo ? QString("Stereo") : QString(modName(p.ofdm.modulation))));
            table_->setItem(i, 3, mkItem(stereo ? QString::fromStdString(linkModeName(p.frame.layered_mode))
                                                : QString(fecName(p.frame.fec_rate))));
            if (stereo)
                table_->item(i, 3)->setToolTip(table_->item(i, 3)->text());
            // The rate of this preset's carrier once loaded.
            LinkRateInputs in;
            {
                std::lock_guard<std::mutex> lock(state_.mtx);
                in = presetRateInputs(state_, p);
            }
            const LinkRate rate = carrierLinkRate(in, 0);
            QString br = "—";
            if (rate.ok)
                br = rate.net_bps >= 1e6
                    ? QString("%1 Mbps").arg(rate.net_bps/1e6, 0,'f',2)
                    : QString("%1 kbps").arg(rate.net_bps/1e3, 0,'f',1);
            table_->setItem(i, 4, mkItem(br));
            table_->item(i, 4)->setToolTip(QString::fromStdString(rate.refusal));
        } else {
            for (int c = 2; c <= 4; ++c)
                table_->setItem(i, c, mkItem("—"));
        }
        table_->setRowHeight(i, 32);
    }
    table_->blockSignals(false);
}

void PresetDialog::onRowDoubleClicked(int row, int /*col*/) {
    if (!state_.presets[static_cast<size_t>(row)].valid) return;
    std::string pin;
    {
        // applyPreset mutates ofdm/frame/modem, which the engine thread
        // reads under state_.mtx every tick — hold the lock for the write.
        std::lock_guard<std::mutex> lock(state_.mtx);
        pin = presetPinProblem(state_, row);
        if (pin.empty()) state_.applyPreset(row);
    }
    if (!showRefusal(row, pin)) return;
    refreshTable();
    emit presetLoaded();   // emitted OUTSIDE the lock (handler re-locks)
}

bool PresetDialog::showRefusal(int row, const std::string& why) {
    if (why.empty()) {
        note_->hide();
        return true;
    }
    note_->setText(QString("Preset %1 not loaded: %2").arg(row + 1).arg(QString::fromStdString(why)));
    note_->show();
    return false;
}

void PresetDialog::onSelectionChanged() {
    auto rows = table_->selectionModel()->selectedRows();
    if (rows.isEmpty()) return;
    int row = rows.first().row();
    slot_spin_->setValue(row + 1);
    if (state_.presets[static_cast<size_t>(row)].valid)
        name_edit_->setText(state_.presets[static_cast<size_t>(row)].name);
}

void PresetDialog::onLoad() {
    auto rows = table_->selectionModel()->selectedRows();
    if (rows.isEmpty()) return;
    int row = rows.first().row();
    if (!state_.presets[static_cast<size_t>(row)].valid) return;
    std::string pin;
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        pin = presetPinProblem(state_, row);
        if (pin.empty()) state_.applyPreset(row);
    }
    if (!showRefusal(row, pin)) return;
    refreshTable();
    emit presetLoaded();   // emitted OUTSIDE the lock (handler re-locks)
}

void PresetDialog::onSave() {
    int slot = slot_spin_->value() - 1;
    if (slot < 0 || slot >= static_cast<int>(NUM_PRESETS)) return;
    QString name = name_edit_->text().trimmed();
    {
        // saveToPreset mutates presets[]/active_preset_slot/preset_modified —
        // all read by the engine thread under state_.mtx. Match onLoad's
        // locking discipline (this path previously wrote them unlocked).
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.saveToPreset(slot);
        if (!name.isEmpty())
            state_.presets[static_cast<size_t>(slot)].setName(name.toUtf8().constData());
    }
    refreshTable();
}

void PresetDialog::onRename() {
    int slot = slot_spin_->value() - 1;
    if (slot < 0 || slot >= static_cast<int>(NUM_PRESETS)) return;
    QString name = name_edit_->text().trimmed();
    {
        std::lock_guard<std::mutex> lock(state_.mtx);
        if (name.isEmpty() || !state_.presets[static_cast<size_t>(slot)].valid) return;
        state_.presets[static_cast<size_t>(slot)].setName(name.toUtf8().constData());
    }
    refreshTable();
}

} // namespace gw
