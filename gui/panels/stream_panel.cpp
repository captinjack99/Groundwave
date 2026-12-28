/**
 * @file stream_panel.cpp
 */
#include "stream_panel.hpp"
#include <QDir>
#include "../audio_engine.hpp"
#include "../style.hpp"
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QFileDialog>
#include <QDialog>
#include <QPushButton>
#include <cstdio>
#include <cstring>
#include <string>

namespace gw {

StreamPanel::StreamPanel(AppState& state, QWidget* parent)
    : QWidget(parent), state_(state)
{
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING,
                              style::dim::PANEL_PADDING);
    root->setSpacing(style::dim::ITEM_SPACING);

    auto* title = new QLabel("MULTI-STREAM AUDIO");
    title->setObjectName("sectionTitle");
    root->addWidget(title);

    // The names go on the air and stand on the listeners' screens.
    {
        auto* row = new QHBoxLayout();
        auto* label = new QLabel("Station name");
        station_name_ = new QLineEdit();
        station_name_->setObjectName("stationName");
        station_name_->setMaxLength(static_cast<int>(kServiceNameBytes));
        station_name_->setPlaceholderText("none: listeners see no name");
        station_name_->setMaximumWidth(320);
        station_name_->setToolTip(
            "Sent to the listeners about once a second, with the streams and "
            "their names (less often on a slow mode, where it would take more "
            "than 1 % of the payload). At most 31 bytes.");
        connect(station_name_, &QLineEdit::editingFinished, this, [this]() { onNameEdited(-1); });
        row->addWidget(label);
        row->addWidget(station_name_);
        row->addStretch();
        root->addLayout(row);
    }

    // Minimum content width sized for the 11-column grid. The dock's
    // scroll area handles overflow on narrow windows; we don't try to
    // compress columns below their natural width because that produces
    // overlapping labels and unreadable spinboxes.
    setMinimumWidth(960);

    auto* grid = new QGridLayout();
    // Column stretch + minimum widths. Stretch governs how extra space
    // is distributed; minimums prevent each column from collapsing
    // below the natural width of its widget (which causes overlap).
    grid->setColumnStretch(0, 0);
    grid->setColumnStretch(1, 1);
    grid->setColumnStretch(2, 1);
    grid->setColumnStretch(3, 1);
    grid->setColumnStretch(4, 1);
    grid->setColumnStretch(5, 1);  // mode (Opus application)
    grid->setColumnStretch(6, 1);  // source
    grid->setColumnStretch(7, 1);  // tone Hz / file button / mic device
    grid->setColumnStretch(8, 0);  // record button
    grid->setColumnStretch(9, 2);  // level
    grid->setColumnStretch(10, 1); // protection (engine report)
    grid->setColumnMinimumWidth(0, 24);   // enable checkbox
    grid->setColumnMinimumWidth(1, 80);   // stream name
    grid->setColumnMinimumWidth(2, 80);   // kbps spinbox
    grid->setColumnMinimumWidth(3, 70);   // weight spinbox
    grid->setColumnMinimumWidth(4, 76);   // channels combo
    grid->setColumnMinimumWidth(5, 90);   // mode combo
    grid->setColumnMinimumWidth(6, 100);  // source combo
    grid->setColumnMinimumWidth(7, 96);   // tone Hz / file / mic
    grid->setColumnMinimumWidth(8, 28);   // rec button
    grid->setColumnMinimumWidth(9, 100);  // level meter
    grid->setColumnMinimumWidth(10, 110); // protection
    grid->setHorizontalSpacing(style::dim::ITEM_SPACING);
    grid->setVerticalSpacing(4);

    grid->addWidget(new QLabel("On"),         0, 0);
    grid->addWidget(new QLabel("Stream"),     0, 1);
    grid->addWidget(new QLabel("kbps"),       0, 2);
    grid->addWidget(new QLabel("Weight"),     0, 3);
    grid->addWidget(new QLabel("Channels"),   0, 4);
    grid->addWidget(new QLabel("Mode"),       0, 5);
    grid->addWidget(new QLabel("Source"),     0, 6);
    grid->addWidget(new QLabel("Tone / File"),0, 7);
    grid->addWidget(new QLabel("Rec"),        0, 8);
    grid->addWidget(new QLabel("Level"),      0, 9);
    grid->addWidget(new QLabel("Protection"), 0, 10);

    for (int i = 0; i < static_cast<int>(MAX_STREAMS); ++i) {
        Row& r = rows_[static_cast<size_t>(i)];

        r.enable = new QCheckBox();
        r.enable->setToolTip(
            "Enable this stream. When enabled it consumes a share of the "
            "total bitrate budget (proportional to its Weight) and its "
            "decoded audio routes to its assigned output channel.");
        r.name   = new QLineEdit();
        r.name->setObjectName(QString("streamName%1").arg(i));
        r.name->setPlaceholderText(QString("Stream %1").arg(i));
        r.name->setMaxLength(static_cast<int>(kServiceNameBytes));
        r.name->setMinimumWidth(90);
        r.name->setToolTip("Name of this stream, sent to the listeners. At most 31 bytes.");
        connect(r.name, &QLineEdit::editingFinished, this,
                [this, id = static_cast<int>(i)]() { onNameEdited(id); });
        r.bitrate = new QSpinBox();
        r.bitrate->setRange(6, 510);
        r.bitrate->setSuffix(" kbps");
        r.bitrate->setToolTip(
            "Opus encoder target bitrate (kbps). Valid Opus range is "
            "6–510. Low end is voice-only; ~32 kbps is music at moderate "
            "quality; 64–128 kbps is good music quality. Effective bitrate "
            "may be lower if the channel budget can't fit all enabled "
            "streams (the coordinator allocates proportionally to Weight).");
        r.weight  = new QDoubleSpinBox();
        r.weight->setRange(0.1, 10.0);
        r.weight->setSingleStep(0.1);
        r.weight->setDecimals(1);
        r.weight->setToolTip(
            "Bandwidth-share weight relative to other enabled streams. "
            "Stream gets share = weight / sum(enabled weights). A 2.0 "
            "weight stream takes twice the bitrate of a 1.0 stream.");
        r.channels = new QComboBox();
        r.channels->addItem("Mono",   1);
        r.channels->addItem("Stereo", 2);
        r.channels->setToolTip(
            "Stereo keeps left and right from the source to the air. A stream "
            "goes out in stereo from 24 kb/s for music (28 with 10 ms frames) "
            "and from 16 kb/s for voice (18 with 10 ms frames); below that "
            "it is sent as mono. The line under the stream says what is sent.");
        r.mode = new QComboBox();
        r.mode->addItem("Audio",    static_cast<int>(OpusApplication::Audio));
        r.mode->addItem("VoIP",     static_cast<int>(OpusApplication::VoIP));
        r.mode->addItem("LowDelay", static_cast<int>(OpusApplication::LowDelay));
        r.mode->setToolTip(
            "Content type of the stream. 'Audio' (default) = music: the "
            "encoder runs the audio application with inband FEC off. "
            "'VoIP' = voice: the VoIP application with inband FEC on "
            "(SILK LBRR) and a loss estimate high enough for it to be "
            "emitted: choose it for talk-radio feeds. 'LowDelay' disables "
            "SILK (CELT only), cutting ~5 ms of algorithmic delay; no "
            "inband FEC. The Protection column shows what the encoder "
            "actually embeds.");
        r.source = new QComboBox();
        r.source->addItem("Test Tone", static_cast<int>(StreamAudioSource::TestTone));
        r.source->addItem("Silence",   static_cast<int>(StreamAudioSource::Silence));
        r.source->addItem("Mic",       static_cast<int>(StreamAudioSource::Microphone));
        // File (looped WAV) is a fully-supported source (engine + the file
        // picker below) but was missing here, so a File-source stream (e.g.
        // loaded from a config) was unselectable and refreshFromState's
        // setCurrentIndex(3) silently no-op'd on a 3-item combo.
        r.source->addItem("File",      static_cast<int>(StreamAudioSource::File));
        r.source->setToolTip(
            "Audio source: Test Tone (programmable sine), Silence (digital "
            "zero for noise-floor measurement), Mic (system default capture "
            "device), File (looped WAV — click the … button to pick).");
        r.tone_hz = new QSpinBox();
        r.tone_hz->setRange(50, 8000);
        r.tone_hz->setValue(440 + i * 110);   // distinct per stream
        r.tone_hz->setSuffix(" Hz");
        r.tone_hz->setToolTip(
            "Test tone frequency. Each stream defaults to a different "
            "frequency so streams are audibly distinguishable on the "
            "decoded side.");
        r.pick_file = new QToolButton();
        r.pick_file->setText("…");
        r.pick_file->setToolTip("Pick WAV file (used when Source = File)");
        r.pick_file->setVisible(false);  // toggled by source change

        // ◉ button: pick a specific capture device for this stream's
        // microphone source. Each enabled mic stream can target a
        // different physical input. Default (system default) shown when
        // input_device == -1.
        r.pick_input = new QToolButton();
        r.pick_input->setText("◉");
        r.pick_input->setToolTip(
            "Pick the capture device for this stream's microphone.\n"
            "Each mic-source stream can use a different physical input,\n"
            "useful for routing two mics through two streams.");
        r.pick_input->setVisible(false);  // shown only when Source = Mic
        r.record_btn = new QToolButton();
        r.record_btn->setText("●");
        r.record_btn->setCheckable(true);
        r.record_btn->setToolTip("Record decoded stream audio to WAV");
        r.record_btn->setStyleSheet(
            "QToolButton { color:#8E8E93; }"
            "QToolButton:checked { color:#FF453A; }"
        );
        r.level = new QProgressBar();
        r.level->setRange(-60, 0);
        r.level->setFormat("%v dBFS");
        r.level->setValue(-60);
        r.protection = new QLabel(QStringLiteral("—"));
        r.protection->setToolTip(
            "Opus loss protection this stream's encoder is embedding, as "
            "reported by the engine: Inband FEC, DRED, both, or PLC only "
            "(concealment, nothing redundant sent). Blank while the stream "
            "is off.");

        const int row = 2 * i + 1;
        grid->addWidget(r.enable,   row, 0);
        grid->addWidget(r.name,     row, 1);
        grid->addWidget(r.bitrate,  row, 2);
        grid->addWidget(r.weight,   row, 3);
        grid->addWidget(r.channels, row, 4);
        grid->addWidget(r.mode,     row, 5);
        grid->addWidget(r.source,   row, 6);
        // Column 7 shares: tone_hz spinbox (when Source=TestTone), the
        // file-picker button (when Source=File), and the input-device
        // picker (when Source=Mic). The Source change handler toggles
        // visibility so only the relevant control appears.
        {
            auto* shared = new QWidget;
            auto* h = new QHBoxLayout(shared);
            h->setContentsMargins(0,0,0,0); h->setSpacing(2);
            h->addWidget(r.tone_hz, 1);
            h->addWidget(r.pick_file);
            h->addWidget(r.pick_input);
            grid->addWidget(shared, row, 7);
        }
        grid->addWidget(r.record_btn, row, 8);
        r.level_right = new QProgressBar();
        r.level_right->setRange(-60, 0);
        r.level_right->setFormat("%v dBFS");
        r.level_right->setValue(-60);
        r.level_right->setVisible(false);
        r.heard = new QLabel();
        r.heard->setToolTip("What this stream has been in the last second: Stereo (left bar "
                            "on top, right bar below) or Mono. Blank when nothing arrives.");
        {
            auto* cell = new QWidget;
            auto* h = new QHBoxLayout(cell);
            h->setContentsMargins(0,0,0,0); h->setSpacing(4);
            h->addWidget(r.heard);
            auto* bars = new QVBoxLayout;
            bars->setContentsMargins(0,0,0,0); bars->setSpacing(1);
            bars->addWidget(r.level);
            bars->addWidget(r.level_right);
            h->addLayout(bars, 1);
            grid->addWidget(cell, row, 9);
        }
        grid->addWidget(r.protection, row, 10);
        // What a stereo stream puts on the air, under its row.
        r.sent = new QLabel();
        r.sent->setObjectName(QString("streamSent%1").arg(i));
        r.sent->setVisible(false);
        grid->addWidget(r.sent, row + 1, 4, 1, 7);

        const int id = i;
        connect(r.enable, &QCheckBox::toggled, this,
                [this, id](bool on){ onEnableToggled(id, on); });
        connect(r.bitrate,
                static_cast<void(QSpinBox::*)(int)>(&QSpinBox::valueChanged),
                this, [this, id](int v){ onBitrateChanged(id, v); });
        connect(r.weight,
                static_cast<void(QDoubleSpinBox::*)(double)>(&QDoubleSpinBox::valueChanged),
                this, [this, id](double v){ onWeightChanged(id, v); });
        connect(r.channels,
                static_cast<void(QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
                this, [this, id](int idx){ onChannelsChanged(id, idx); });
        connect(r.mode,
                static_cast<void(QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
                this, [this, id](int idx){
                    if (updating_) return;
                    if (id < 0 || id >= static_cast<int>(MAX_STREAMS)) return;
                    {
                        std::lock_guard<std::mutex> lk(state_.mtx);
                        auto v = static_cast<OpusApplication>(idx);
                        state_.stream_configs[static_cast<size_t>(id)].app = v;
                    }
                    emit streamConfigChanged();
                });
        connect(r.source,
                static_cast<void(QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
                this, [this, id](int idx){ onSourceChanged(id, idx); });
        connect(r.tone_hz,
                static_cast<void(QSpinBox::*)(int)>(&QSpinBox::valueChanged),
                this, [this, id](int hz){ onToneFreqChanged(id, hz); });
        connect(r.pick_file, &QToolButton::clicked, this,
                [this, id]{ onPickFile(id); });
        connect(r.pick_input, &QToolButton::clicked, this,
                [this, id]{ onPickInputDevice(id); });
        connect(r.record_btn, &QToolButton::toggled, this,
                [this, id](bool){ onToggleRecord(id); });
    }
    root->addLayout(grid);
    root->addStretch();
    refreshFromState();
}

void StreamPanel::refreshFromState() {
    updating_ = true;
    std::lock_guard<std::mutex> lk(state_.mtx);
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        const auto& sc = state_.stream_configs[i];
        Row& r = rows_[i];
        r.enable->setChecked(sc.enabled);
        r.bitrate->setValue(static_cast<int>(sc.bitrate_bps / 1000));
        r.weight->setValue(static_cast<double>(sc.weight));
        r.channels->setCurrentIndex(sc.channels == 2 ? 1 : 0);
        r.mode->setCurrentIndex(static_cast<int>(sc.app));
        r.source->setCurrentIndex(static_cast<int>(sc.source));
        r.tone_hz->setValue(static_cast<int>(sc.tone_freq_hz));
        // Toggle the shared column-7 widget per source: tone Hz for
        // TestTone, file picker for File, device picker for Mic.
        r.tone_hz->setVisible(sc.source == StreamAudioSource::TestTone);
        r.pick_file->setVisible(sc.source == StreamAudioSource::File);
        r.pick_input->setVisible(sc.source == StreamAudioSource::Microphone);
        r.name->setText(QString::fromUtf8(sc.name));
    }
    station_name_->setText(QString::fromUtf8(state_.station_name));
    updating_ = false;
}

void StreamPanel::onStreamLevels(const std::array<float, MAX_STREAMS>& rms_db) {
    std::array<float, MAX_STREAMS> right;
    std::array<StreamImage, MAX_STREAMS> heard;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        right = state_.stream_rms_right_db;
        heard = state_.stream_audio;
    }
    const auto bar = [](float db) { return std::clamp(static_cast<int>(db), -60, 0); };
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        rows_[i].level->setValue(bar(rms_db[i]));
        rows_[i].level_right->setValue(bar(right[i]));
        rows_[i].level_right->setVisible(twoChannels(heard[i].kind));
        rows_[i].heard->setText(QString::fromStdString(streamHeardText(heard[i])));
        // The engine ends a recording by itself, on a full disk for one.
        QToolButton* rec = rows_[i].record_btn;
        if (engine_ && rec->isChecked() && !engine_->isStreamRecording(i)) {
            const QSignalBlocker quiet(rec);
            rec->setChecked(false);
        }
    }
}

void StreamPanel::refreshProtection() {
    std::array<std::string, MAX_STREAMS> prot, sent;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        prot = state_.engine_status.stream_protection;
        sent = state_.engine_status.stream_sent;
    }
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        rows_[i].protection->setText(prot[i].empty()
            ? QStringLiteral("—") : QString::fromStdString(prot[i]));
        rows_[i].sent->setText(QString::fromStdString(sent[i]));
        rows_[i].sent->setVisible(!sent[i].empty());
    }
}

void StreamPanel::onNameEdited(int id) {
    if (updating_ || id >= static_cast<int>(MAX_STREAMS)) return;
    QLineEdit* edit = id < 0 ? station_name_ : rows_[static_cast<size_t>(id)].name;
    const std::string name = cleanServiceName(edit->text().toStdString());
    edit->setText(QString::fromStdString(name));
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        char* dst = id < 0 ? state_.station_name : state_.stream_configs[static_cast<size_t>(id)].name;
        if (name == dst) return;
        std::memcpy(dst, name.c_str(), name.size() + 1);
    }
    // Not streamConfigChanged: the engine reads names as it sends, and nothing is built from them.
    emit namesChanged();
}

void StreamPanel::onEnableToggled(int id, bool on) {
    if (updating_) return;
    if (id < 0 || id >= static_cast<int>(MAX_STREAMS)) return;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        state_.stream_configs[static_cast<size_t>(id)].enabled = on;
    }
    emit streamConfigChanged();
}

void StreamPanel::onBitrateChanged(int id, int kbps) {
    if (updating_) return;
    if (id < 0 || id >= static_cast<int>(MAX_STREAMS)) return;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        state_.stream_configs[static_cast<size_t>(id)].bitrate_bps =
            static_cast<uint32_t>(kbps) * 1000u;
    }
    emit streamConfigChanged();
}

void StreamPanel::onWeightChanged(int id, double w) {
    if (updating_) return;
    if (id < 0 || id >= static_cast<int>(MAX_STREAMS)) return;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        state_.stream_configs[static_cast<size_t>(id)].weight =
            static_cast<float>(w);
    }
    emit streamConfigChanged();
}

void StreamPanel::onChannelsChanged(int id, int idx) {
    if (updating_) return;
    if (id < 0 || id >= static_cast<int>(MAX_STREAMS)) return;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        state_.stream_configs[static_cast<size_t>(id)].channels =
            (idx == 1) ? 2 : 1;
    }
    emit streamConfigChanged();
}

void StreamPanel::onSourceChanged(int id, int idx) {
    if (updating_) return;
    if (id < 0 || id >= static_cast<int>(MAX_STREAMS)) return;
    StreamAudioSource src = static_cast<StreamAudioSource>(idx);
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        state_.stream_configs[static_cast<size_t>(id)].source = src;
    }
    auto& r = rows_[static_cast<size_t>(id)];
    r.tone_hz->setVisible(src == StreamAudioSource::TestTone);
    r.pick_file->setVisible(src == StreamAudioSource::File);
    r.pick_input->setVisible(src == StreamAudioSource::Microphone);
    emit streamConfigChanged();
}

void StreamPanel::onPickFile(int id) {
    if (id < 0 || id >= static_cast<int>(MAX_STREAMS)) return;
    QString path = QFileDialog::getOpenFileName(this,
        "Pick WAV file for stream", QString(),
        "WAV files (*.wav);;All files (*)");
    if (path.isEmpty()) return;
    QByteArray utf8 = path.toUtf8();
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        auto& sc = state_.stream_configs[static_cast<size_t>(id)];
        std::strncpy(sc.file_path, utf8.constData(), sizeof(sc.file_path) - 1);
        sc.file_path[sizeof(sc.file_path) - 1] = '\0';
    }
    rows_[static_cast<size_t>(id)].pick_file->setToolTip(path);
    emit streamConfigChanged();
}

void StreamPanel::onPickInputDevice(int id) {
    if (id < 0 || id >= static_cast<int>(MAX_STREAMS)) return;
    if (!engine_) return;

    // Build a small picker dialog: list of capture devices + a default
    // entry. Selection writes back to state_.stream_configs[id].input_device
    // and input_device_name.
    auto devices = engine_->enumerateCaptureDevices();

    QDialog dlg(this);
    dlg.setWindowTitle(QString("Input device: Stream %1").arg(id));
    dlg.setMinimumWidth(360);
    auto* lay = new QVBoxLayout(&dlg);
    auto* heading = new QLabel(
        "<b>Pick capture device for this stream</b><br/>"
        "<span style=\"color:#8E8E93;\">"
        "Two streams using the same device share one capture session."
        "</span>");
    heading->setTextFormat(Qt::RichText);
    heading->setWordWrap(true);
    lay->addWidget(heading);

    auto* combo = new QComboBox();
    combo->addItem("System Default", -1);
    int current_idx = 0;
    int target_dev = -1;
    std::string target_name;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        const auto& sc = state_.stream_configs[static_cast<size_t>(id)];
        target_dev  = sc.input_device;
        target_name = sc.input_device_name;
    }
    // The stored index is a position in an earlier enumeration; this list is
    // a new one. Select the stream's device by name (the index settling a
    // name several devices share), and by index only when it has no name.
    size_t name_matches = 0;
    for (const auto& d : devices) name_matches += (d.name == target_name) ? 1u : 0u;
    for (size_t i = 0; i < devices.size(); ++i) {
        QString label = QString::fromUtf8(devices[i].name.c_str());
        if (devices[i].is_default) label += "  (default)";
        combo->addItem(label, static_cast<int>(i));
        const bool is_target = target_name.empty()
            ? static_cast<int>(i) == target_dev
            : (devices[i].name == target_name &&
               (name_matches == 1 || static_cast<int>(i) == target_dev));
        if (is_target) current_idx = combo->count() - 1;
    }
    if (!target_name.empty() && current_idx == 0) {
        // The chosen device is not in the list: say so instead of showing it
        // as the default (which is not what the engine opens).
        combo->addItem(QString("%1  (not present)")
                           .arg(QString::fromStdString(target_name)), -2);
        current_idx = combo->count() - 1;
    }
    if (target_dev == -1 && target_name.empty()) current_idx = 0;
    combo->setCurrentIndex(current_idx);
    lay->addWidget(combo);

    auto* btn_row = new QHBoxLayout();
    btn_row->addStretch();
    auto* cancel = new QPushButton("Cancel");
    auto* ok     = new QPushButton("Apply");
    ok->setDefault(true);
    btn_row->addWidget(cancel);
    btn_row->addWidget(ok);
    lay->addLayout(btn_row);
    connect(cancel, &QPushButton::clicked, &dlg, &QDialog::reject);
    connect(ok,     &QPushButton::clicked, &dlg, &QDialog::accept);

    if (dlg.exec() != QDialog::Accepted) return;

    const int chosen = combo->currentData().toInt();
    if (chosen == -2) return;   // left on the missing device: nothing changed
    {
        // The name travels with the index: the engine opens the capture
        // device from its own enumeration, where the index may belong to
        // another input by then.
        std::lock_guard<std::mutex> lk(state_.mtx);
        auto& sc = state_.stream_configs[static_cast<size_t>(id)];
        sc.input_device = chosen;
        const std::string name = (chosen >= 0 &&
                                  static_cast<size_t>(chosen) < devices.size())
            ? devices[static_cast<size_t>(chosen)].name : std::string();
        std::strncpy(sc.input_device_name, name.c_str(),
                     sizeof(sc.input_device_name) - 1);
        sc.input_device_name[sizeof(sc.input_device_name) - 1] = '\0';
    }
    QString tip = (chosen == -1) ? QString("System default")
                                 : combo->currentText();
    rows_[static_cast<size_t>(id)].pick_input->setToolTip(
        QString("Input device: %1\n\nClick to change.").arg(tip));
    emit streamConfigChanged();
}

void StreamPanel::onToggleRecord(int id) {
    if (id < 0 || id >= static_cast<int>(MAX_STREAMS)) return;
    if (!engine_) return;
    auto& btn = rows_[static_cast<size_t>(id)].record_btn;
    bool want_record = btn->isChecked();
    if (want_record) {
        QString path = QFileDialog::getSaveFileName(this,
            QString("Record stream %1 audio").arg(id), QString(),
            "WAV files (*.wav);;All files (*)");
        if (path.isEmpty()) {
            btn->setChecked(false);
            return;
        }
        if (!recordStreamTo(id, path)) btn->setChecked(false);
    } else {
        engine_->stopStreamRecording(static_cast<size_t>(id));
    }
}

bool StreamPanel::recordStreamTo(int id, const QString& path) {
    if (!engine_) return false;
    if (engine_->startStreamRecording(static_cast<size_t>(id),
                                      QDir::toNativeSeparators(path).toStdString()))
        return true;
    emit notice(QString::fromStdString(engine_->lastFileError()));
    return false;
}

void StreamPanel::onToneFreqChanged(int id, int hz) {
    if (updating_) return;
    if (id < 0 || id >= static_cast<int>(MAX_STREAMS)) return;
    {
        std::lock_guard<std::mutex> lk(state_.mtx);
        state_.stream_configs[static_cast<size_t>(id)].tone_freq_hz =
            static_cast<float>(hz);
    }
    emit streamConfigChanged();
}

} // namespace gw
