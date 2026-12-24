/**
 * @file stereo_dialog.cpp
 */
#include "stereo_dialog.hpp"

#include <QHeaderView>
#include <QPushButton>
#include <QStringList>
#include <QVBoxLayout>

namespace gw {

std::array<StereoModeFigures, kLinkModeLayeredCount> stereoModeFigures(const LinkRateInputs& in) {
    std::array<StereoModeFigures, kLinkModeLayeredCount> out{};
    for (size_t i = 0; i < kLinkModeLayeredCount; ++i) {
        StereoModeFigures& f = out[i];
        f.mode          = static_cast<uint8_t>(kLinkModeLayeredFrom + i);
        f.mid_needs_db  = linkModeLossPointDb(f.mode);
        f.side_needs_db = linkModeLpLossPointDb(f.mode);
        LinkRateInputs with = in;
        with.frame.layered_mode = f.mode;
        CarrierLinkConfig cfg;
        const LinkRate r = carrierLinkRate(with, 0, &cfg);
        if (!r.ok) {
            f.refusal = r.refusal;
            continue;
        }
        f.mid_bps  = r.layer_bps[0];
        f.side_bps = r.layer_bps[1];
        const CarrierLayeredVoice voice = carrierLayeredVoice(cfg, f.mode);
        if (voice.fit != CarrierVoiceFit::Fits) f.refusal = voice.why;
    }
    return out;
}

uint8_t proposedStereoMode(const std::array<StereoModeFigures, kLinkModeLayeredCount>& figures) {
    for (double floor_bps : {kStereoGoodSideBps, 0.0}) {
        const StereoModeFigures* best = nullptr;
        for (const StereoModeFigures& f : figures) {
            if (!f.refusal.empty() || f.side_bps < floor_bps) continue;
            // Lowest Side need; of equals, the one whose Mid reaches further.
            if (!best || f.side_needs_db < best->side_needs_db ||
                (f.side_needs_db == best->side_needs_db && f.mid_needs_db < best->mid_needs_db))
                best = &f;
        }
        if (best) return best->mode;
    }
    return 0;
}

StereoDialog::StereoDialog(const LinkRateInputs& in, QWidget* parent) : QDialog(parent) {
    setWindowTitle("Stereo on Two Layers");
    resize(640, 620);
    auto* box = new QVBoxLayout(this);

    auto* explain = new QLabel(
        "The program is sent as Mid (the mono sum) on a strong layer and Side (the stereo "
        "difference) on a weak layer of the same signal. Listeners with a weak signal keep "
        "the program in mono, and stereo comes with a stronger one.");
    explain->setWordWrap(true);
    box->addWidget(explain);
    flow_ = new HierFlowWidget;
    box->addWidget(flow_);

    enable_ = new QCheckBox("Send stereo on two layers");
    enable_->setObjectName("stereo_enable");
    box->addWidget(enable_);

    list_ = new QTreeWidget;
    list_->setObjectName("stereo_modes");
    list_->setRootIsDecorated(false);
    list_->setUniformRowHeights(true);
    list_->setHeaderLabels(QStringList{"Mid rate", "Side rate", "Ratio", "Mid kb/s", "Side kb/s",
                                       "Mid needs", "Side needs"});
    list_->header()->setSectionResizeMode(QHeaderView::Stretch);
    box->addWidget(list_, 1);

    none_ = new QLabel;
    none_->setObjectName("stereo_none");
    none_->setWordWrap(true);
    box->addWidget(none_);
    note_ = new QLabel;
    note_->setObjectName("stereo_note");
    note_->setWordWrap(true);
    box->addWidget(note_);

    auto* units = new QLabel(
        "\"Needs\" is the signal to noise ratio per subcarrier (Es/N0) at which 1 % of a "
        "layer's codewords are lost. A higher ratio of the layers favors Mid.");
    units->setWordWrap(true);
    box->addWidget(units);

    buttons_ = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    box->addWidget(buttons_);
    connect(buttons_, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons_, &QDialogButtonBox::rejected, this, &QDialog::reject);

    figures_ = stereoModeFigures(in);
    set_mode_ = in.frame.layered_mode;
    enable_->setChecked(set_mode_ != 0);
    connect(enable_, &QCheckBox::toggled, this, [this]() { refreshNotes(); });
    connect(list_, &QTreeWidget::currentItemChanged, this, [this]() { refreshNotes(); });
    fill(in.frame.layered_mode != 0 ? in.frame.layered_mode : proposedStereoMode(figures_));
}

void StereoDialog::setCarrier(const LinkRateInputs& in) {
    const QTreeWidgetItem* item = list_->currentItem();
    uint8_t select = item ? static_cast<uint8_t>(item->data(0, Qt::UserRole).toInt()) : uint8_t{0};
    figures_ = stereoModeFigures(in);
    if (in.frame.layered_mode != set_mode_) {
        set_mode_ = in.frame.layered_mode;
        if (set_mode_ != 0) select = set_mode_;
        enable_->setChecked(set_mode_ != 0);
    }
    fill(select != 0 ? select : proposedStereoMode(figures_));
}

void StereoDialog::fill(uint8_t select) {
    list_->clear();
    bool any = false;
    QTreeWidgetItem* current = nullptr;
    for (const StereoModeFigures& f : figures_) {
        const LinkMode* m = linkMode(f.mode);
        const auto kbit = [](double bps) {
            return bps > 0.0 ? QString::number(bps / 1000.0, 'f', 1) : QStringLiteral("—");
        };
        auto* item = new QTreeWidgetItem(list_, QStringList{
            fecRateName(linkMode(m->hp_mode)->rate), fecRateName(linkMode(m->lp_mode)->rate),
            QString::number(m->hierarchy), kbit(f.mid_bps), kbit(f.side_bps),
            QString("%1 dB").arg(f.mid_needs_db, 0, 'f', 1),
            QString("%1 dB").arg(f.side_needs_db, 0, 'f', 1)});
        item->setData(0, Qt::UserRole, int(f.mode));
        if (!f.refusal.empty()) {
            item->setDisabled(true);
            for (int c = 0; c < item->columnCount(); ++c)
                item->setToolTip(c, QString::fromStdString(f.refusal));
        } else {
            any = true;
        }
        if (f.mode == select) current = item;
    }
    if (current) list_->setCurrentItem(current);

    // When nothing fits: the voice rule's sentence where it says so, else the
    // first refusal.
    QString why;
    if (!any) {
        why = QString::fromStdString(figures_[0].refusal);
        for (const StereoModeFigures& f : figures_)
            if (f.mid_bps > 0.0) { why = QString::fromStdString(f.refusal); break; }
    }
    none_->setText(why);
    none_->setVisible(!any);
    // Off stays possible: a mode that no longer fits can be switched off.
    enable_->setEnabled(any || enable_->isChecked());
    refreshNotes();
}

uint8_t StereoDialog::selectedMode() const {
    if (!enable_->isChecked() || !list_->currentItem()) return 0;
    return static_cast<uint8_t>(list_->currentItem()->data(0, Qt::UserRole).toInt());
}

void StereoDialog::refreshNotes() {
    const bool on = enable_->isChecked();
    list_->setEnabled(on);
    const QTreeWidgetItem* item = list_->currentItem();
    const bool usable = item && !item->isDisabled();
    buttons_->button(QDialogButtonBox::Ok)->setEnabled(!on || usable);

    const int row = item ? list_->indexOfTopLevelItem(const_cast<QTreeWidgetItem*>(item)) : -1;
    const StereoModeFigures* f = on && row >= 0 ? &figures_[static_cast<size_t>(row)] : nullptr;
    flow_->setLayers(f ? f->mode : uint8_t{0}, f ? f->mid_bps : 0.0, f ? f->side_bps : 0.0);

    QString note;
    if (on && usable) {
        const double side = f->side_bps;
        if (side < kStereoGoodSideBps)
            note = QString("Side gets %1 kb/s here. Under %2 kb/s the stereo image is rough.")
                       .arg(side / 1000.0, 0, 'f', 1)
                       .arg(kStereoGoodSideBps / 1000.0, 0, 'f', 0);
    }
    note_->setText(note);
    note_->setVisible(!note.isEmpty());
}

} // namespace gw
