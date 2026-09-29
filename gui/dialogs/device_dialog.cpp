/**
 * @file device_dialog.cpp
 * @brief Hardware audio device selection dialog implementation
 */
#include "device_dialog.hpp"
#include "../style.hpp"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGroupBox>
#include <QFormLayout>

namespace gw {

DeviceDialog::DeviceDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle("Audio Device Selection");
    setFixedSize(420, 320);
    buildUi();
    enumerateDevices();
}

void DeviceDialog::buildUi() {
    auto* main_layout = new QVBoxLayout(this);
    main_layout->setContentsMargins(20, 20, 20, 20);
    main_layout->setSpacing(12);

    // Enable checkbox
    hw_enable_check_ = new QCheckBox("Enable hardware audio I/O");
    hw_enable_check_->setStyleSheet(
        "QCheckBox { color: " + style::textMain().name() + "; font-size: 13px; }"
        "QCheckBox::indicator { width: 16px; height: 16px; }");
    main_layout->addWidget(hw_enable_check_);

    // Device group
    auto* dev_group = new QGroupBox("Devices");
    dev_group->setStyleSheet(
        "QGroupBox { color: #8E8E93; font-size: 12px; "
        "border: 1px solid #2C2C34; border-radius: 6px; "
        "margin-top: 8px; padding-top: 16px; }"
        "QGroupBox::title { subcontrol-origin: margin; left: 12px; }");
    auto* form = new QFormLayout(dev_group);
    form->setContentsMargins(12, 12, 12, 12);
    form->setSpacing(8);

    auto combo_style = QString(
        "QComboBox { background: #1C1C24; color: #F2F2F7; border: 1px solid #2C2C34; "
        "border-radius: 4px; padding: 4px 8px; font-size: 12px; }"
        "QComboBox:disabled { color: #48484E; }"
        "QComboBox::drop-down { border: none; }"
        "QComboBox QAbstractItemView { background: #1C1C24; color: #F2F2F7; "
        "selection-background-color: #0A84FF; }");

    // Labels sit on the dialog ground: themed. The combos and buttons are
    // self-contained dark controls and read the same on either ground.
    auto label_style = QString("color: %1; font-size: 12px;")
                           .arg(style::textDim().name());

    pb_combo_ = new QComboBox;
    pb_combo_->setStyleSheet(combo_style);
    pb_combo_->setMinimumWidth(260);
    auto* pb_label = new QLabel("Playback:");
    pb_label->setStyleSheet(label_style);
    form->addRow(pb_label, pb_combo_);

    cap_combo_ = new QComboBox;
    cap_combo_->setStyleSheet(combo_style);
    cap_combo_->setMinimumWidth(260);
    auto* cap_label = new QLabel("Capture:");
    cap_label->setStyleSheet(label_style);
    form->addRow(cap_label, cap_combo_);

    main_layout->addWidget(dev_group);

    // Status
    status_label_ = new QLabel;
    status_label_->setStyleSheet(QString("color: %1; font-size: 11px;")
                                     .arg(style::textDim().name()));
    status_label_->setWordWrap(true);
    main_layout->addWidget(status_label_);

    main_layout->addStretch();

    // Buttons
    auto* btn_layout = new QHBoxLayout;
    btn_layout->addStretch();

    cancel_btn_ = new QPushButton("Cancel");
    cancel_btn_->setFixedWidth(80);
    cancel_btn_->setStyleSheet(
        "QPushButton { background: #2C2C34; color: #F2F2F7; "
        "border-radius: 4px; padding: 6px; font-size: 12px; }"
        "QPushButton:hover { background: #3A3A44; }");
    connect(cancel_btn_, &QPushButton::clicked, this, &QDialog::reject);

    ok_btn_ = new QPushButton("Apply");
    ok_btn_->setFixedWidth(80);
    ok_btn_->setStyleSheet(
        "QPushButton { background: #0A84FF; color: #FFFFFF; "
        "border-radius: 4px; padding: 6px; font-size: 12px; font-weight: 500; }"
        "QPushButton:hover { background: #409CFF; }");
    connect(ok_btn_, &QPushButton::clicked, this, &DeviceDialog::onAccept);

    btn_layout->addWidget(cancel_btn_);
    btn_layout->addWidget(ok_btn_);
    main_layout->addLayout(btn_layout);

    // Wire enable checkbox to combos
    connect(hw_enable_check_, &QCheckBox::toggled, [this](bool on) {
        pb_combo_->setEnabled(on);
        cap_combo_->setEnabled(on);
    });
    pb_combo_->setEnabled(false);
    cap_combo_->setEnabled(false);
}

void DeviceDialog::enumerateDevices() {
    pb_combo_->clear();
    cap_combo_->clear();
    pb_combo_->addItem("System Default", -1);
    cap_combo_->addItem("System Default", -1);

    // Try to enumerate hardware devices
    HWAudioDevice hw;
    if (hw.init()) {
        pb_devices_  = hw.playbackDevices();
        cap_devices_ = hw.captureDevices();

        for (const auto& d : pb_devices_) {
            QString name = QString::fromStdString(d.name);
            if (d.is_default) name += " (default)";
            pb_combo_->addItem(name, static_cast<int>(d.id));
        }
        for (const auto& d : cap_devices_) {
            QString name = QString::fromStdString(d.name);
            if (d.is_default) name += " (default)";
            cap_combo_->addItem(name, static_cast<int>(d.id));
        }

        status_label_->setText(
            QString("Found %1 playback and %2 capture device(s).")
                .arg(pb_devices_.size())
                .arg(cap_devices_.size()));
    } else {
        status_label_->setText(
            "Hardware audio not available. Build with -DGW_ENABLE_AUDIO=ON "
            "to enable real soundcard I/O.");
        hw_enable_check_->setEnabled(false);
    }
}

void DeviceDialog::setCurrentConfig(const HWAudioConfig& sel, bool hw_enabled) {
    // The engine's selection names its devices by identity; this dialog's
    // list is a separate enumeration, so the position is looked up here: by
    // id, then by name (the index settling a name several devices share).
    // A chosen device that is not in the list gets an entry of its own
    // rather than silently becoming another device or the default.
    auto find = [](const std::vector<AudioDeviceInfo>& devs, int index,
                   const std::vector<uint8_t>& id, const std::string& name) {
        if (id.empty() && name.empty()) return index;       // -1 = default
        if (!id.empty()) {
            for (size_t i = 0; i < devs.size(); ++i)
                if (devs[i].raw_id == id) return static_cast<int>(i);
        }
        int match = -1, count = 0;
        for (size_t i = 0; i < devs.size(); ++i) {
            if (!name.empty() && devs[i].name == name) {
                if (count++ == 0) match = static_cast<int>(i);
            }
        }
        if (count == 1) return match;
        if (count > 1 && index >= 0 && index < static_cast<int>(devs.size()) &&
            devs[static_cast<size_t>(index)].name == name) {
            return index;
        }
        return kMissingDevice;
    };
    init_pb_  = find(pb_devices_,  sel.playback_device, sel.playback_raw_id,
                     sel.playback_name);
    init_cap_ = find(cap_devices_, sel.capture_device,  sel.capture_raw_id,
                     sel.capture_name);
    init_enabled_ = hw_enabled;

    hw_enable_check_->setChecked(hw_enabled);
    pb_combo_->setEnabled(hw_enabled);
    cap_combo_->setEnabled(hw_enabled);

    // Select the combo entries whose item-data matches (combos are keyed by
    // position in this dialog's list, -1 = System Default).
    auto selectByData = [](QComboBox* c, int id, const std::string& name) {
        if (id == kMissingDevice) {
            c->addItem(QString("%1  (not present)")
                           .arg(QString::fromStdString(name)), kMissingDevice);
            c->setCurrentIndex(c->count() - 1);
            return;
        }
        for (int i = 0; i < c->count(); ++i)
            if (c->itemData(i).toInt() == id) { c->setCurrentIndex(i); return; }
        c->setCurrentIndex(0);  // fall back to System Default
    };
    selectByData(pb_combo_,  init_pb_,  sel.playback_name);
    selectByData(cap_combo_, init_cap_, sel.capture_name);
}

void DeviceDialog::onAccept() {
    hw_enabled_ = hw_enable_check_->isChecked();
    pb_device_  = pb_combo_->currentData().toInt();
    cap_device_ = cap_combo_->currentData().toInt();
    // Only emit (which triggers a DSP rebuild) when something actually
    // changed. Previously the dialog always opened "disabled" and Apply
    // unconditionally emitted (-1,-1,false), silently turning OFF whatever
    // HW audio the user already had running. (#29)
    if (hw_enabled_ != init_enabled_ ||
        pb_device_  != init_pb_      ||
        cap_device_ != init_cap_) {
        emit deviceConfigChanged(pb_device_, cap_device_, hw_enabled_);
    }
    accept();
}

} // namespace gw
