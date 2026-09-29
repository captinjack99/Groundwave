/**
 * @file device_dialog.hpp
 * @brief Hardware audio device selection dialog
 *
 * Allows the user to choose playback and capture audio devices
 * from the enumerated hardware list (via HWAudioDevice).
 */
#pragma once

#include "../../include/app_state.hpp"
#include "../../include/hw_audio.hpp"
#include "../style.hpp"

#include <QDialog>
#include <QComboBox>
#include <QLabel>
#include <QPushButton>
#include <QCheckBox>

namespace gw {

class DeviceDialog : public QDialog {
    Q_OBJECT
public:
    explicit DeviceDialog(QWidget* parent = nullptr);

    /** Seed the dialog from the engine's current audio config so it opens
     *  reflecting the real state (instead of always "disabled / System
     *  Default", which made Apply silently turn HW audio OFF). Call after
     *  construction (the device combos are already populated). The devices
     *  are selected by the identity in `sel` (HWAudioConfig's raw ids and
     *  names), since the engine's indices come from another enumeration;
     *  the index is used only when no identity is given. */
    void setCurrentConfig(const HWAudioConfig& sel, bool hw_enabled);

    /** Combo value of a chosen device that is not in this dialog's list
     *  (unplugged). deviceConfigChanged() passes it through for a direction
     *  the user left on it: keep that direction's selection as it was. */
    static constexpr int kMissingDevice = -2;

    int  selectedPlaybackDevice() const { return pb_device_; }
    int  selectedCaptureDevice()  const { return cap_device_; }
    bool hwAudioEnabled()         const { return hw_enabled_; }

    /** Device names for persistence. Enumeration INDICES are not stable
     *  across reboots or hot-plug, so the saved config stores names and
     *  re-resolves them at startup. Empty string for default/-1 or
     *  out-of-range indices. */
    QString playbackDeviceName(int idx) const {
        return (idx >= 0 && idx < static_cast<int>(pb_devices_.size()))
            ? QString::fromStdString(pb_devices_[static_cast<size_t>(idx)].name)
            : QString();
    }
    QString captureDeviceName(int idx) const {
        return (idx >= 0 && idx < static_cast<int>(cap_devices_.size()))
            ? QString::fromStdString(cap_devices_[static_cast<size_t>(idx)].name)
            : QString();
    }
    /** Backend device ids (AudioDeviceInfo::raw_id) of the dialog's own
     *  enumeration, for the engine to find the same device in its own.
     *  Empty for default/-1 or out-of-range indices. */
    std::vector<uint8_t> playbackDeviceId(int idx) const {
        return (idx >= 0 && idx < static_cast<int>(pb_devices_.size()))
            ? pb_devices_[static_cast<size_t>(idx)].raw_id
            : std::vector<uint8_t>();
    }
    std::vector<uint8_t> captureDeviceId(int idx) const {
        return (idx >= 0 && idx < static_cast<int>(cap_devices_.size()))
            ? cap_devices_[static_cast<size_t>(idx)].raw_id
            : std::vector<uint8_t>();
    }

signals:
    void deviceConfigChanged(int playback_device, int capture_device, bool hw_enabled);

private slots:
    void onAccept();

private:
    void buildUi();
    void enumerateDevices();

    QCheckBox*   hw_enable_check_  = nullptr;
    QComboBox*   pb_combo_         = nullptr;
    QComboBox*   cap_combo_        = nullptr;
    QLabel*      status_label_     = nullptr;
    QPushButton* ok_btn_           = nullptr;
    QPushButton* cancel_btn_       = nullptr;

    int  pb_device_   = -1;
    int  cap_device_  = -1;
    bool hw_enabled_  = false;

    // Initial (seeded) state, for change detection in onAccept.
    int  init_pb_      = -1;
    int  init_cap_     = -1;
    bool init_enabled_ = false;

    std::vector<AudioDeviceInfo> pb_devices_;
    std::vector<AudioDeviceInfo> cap_devices_;
};

} // namespace gw
