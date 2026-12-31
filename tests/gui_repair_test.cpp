/**
 * @file gui_repair_test.cpp
 * @brief The transmit, alarm, and file controls of the window, driven as a
 *        user drives them, with the engine in software loopback.
 *
 * Every channel of the channel list is picked on the real panel and has to
 * deliver audio; a channel the device cannot carry is refused; the alarms after
 * the signal goes; what the window says when transmit is keyed; the times of
 * the alarm log; a recording that cannot start; and configuration files, which
 * are written and read with the state lock free.
 */
#include "audio_engine.hpp"
#include "data_bridge.hpp"
#include "main_window.hpp"
#include "dialogs/preset_dialog.hpp"
#include "dialogs/stereo_dialog.hpp"
#include "panels/alarm_panel.hpp"
#include "panels/info_panel.hpp"
#include "widgets/constellation_widget.hpp"
#include "panels/link_budget_panel.hpp"
#include "panels/param_edit.hpp"
#include "panels/rx_panel.hpp"
#include "panels/stream_panel.hpp"
#include "panels/tx_panel.hpp"
#include "fcc_sca.hpp"
#include "link_rate.hpp"

#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QTreeWidget>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMenu>
#include <QMenuBar>
#include <QPushButton>
#include <QRegularExpression>
#include <QSettings>
#include <QSpinBox>
#include <QStatusBar>
#include <QTableWidget>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <string>
#include <thread>
#include <tuple>

namespace gw {
struct EngineLinkPeer {
    static uint64_t received(AudioEngine& e) {
        return e.carriers_[0].received_packets[0].load();
    }
};
} // namespace gw

using namespace gw;

namespace {

int g_fail = 0;

void check(bool ok, const std::string& what) {
    std::printf("  [%s] %s\n", ok ? "ok" : "FAIL", what.c_str());
    if (!ok) ++g_fail;
    std::fflush(stdout);
}

void spin(int ms) {
    QElapsedTimer t;
    t.start();
    while (t.elapsed() < ms) QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
}

bool waitFor(int ms, const std::function<bool()>& done) {
    QElapsedTimer t;
    t.start();
    while (!done()) {
        if (t.elapsed() > ms) return false;
        spin(20);
    }
    return true;
}

QComboBox* comboWith(QWidget& w, const QString& prefix) {
    for (QComboBox* c : w.findChildren<QComboBox*>())
        for (int i = 0; i < c->count(); ++i)
            if (c->itemText(i).startsWith(prefix)) return c;
    return nullptr;
}

/** A transmit panel and an engine in loopback, wired as the window wires them. */
struct Rig {
    AppState state;
    DataBridge bridge{state};
    AudioEngine engine{state, bridge};
    TxPanel panel{state};
    QString refusal, note;

    explicit Rig(float snr = -1.f) {
        if (snr >= 0.f) {
            AudioEngineConfig cfg = engine.engineConfig();
            cfg.loopback_snr = snr;
            engine.setEngineConfig(cfg);
        }
        panel.refreshFromState();
        QObject::connect(&panel, &TxPanel::configChanged, &engine, &AudioEngine::onConfigChanged);
        QObject::connect(&panel, &TxPanel::editRejected, [this](const QString& w) { refusal = w; });
        QObject::connect(&panel, &TxPanel::editNote, [this](const QString& n) { note = n; });
    }
    ~Rig() { engine.shutdown(); bridge.stop(); }
    bool start() {
        bool up = false;
        auto c = QObject::connect(&engine, &AudioEngine::engineStarted, [&up]() { up = true; });
        bridge.start();
        engine.startup();
        const bool ok = waitFor(30000, [&up]() { return up; });
        QObject::disconnect(c);
        return ok;
    }
    void key() { panel.findChild<QPushButton*>("txBtn")->click(); }
};

void channels() {
    std::printf("\n--- every channel from a fresh start ---\n");
    for (int k = 1; k <= 10; ++k) {
        Rig r;
        QComboBox* list = comboWith(r.panel, "SCA 67");
        if (!list || !r.start()) { check(false, "panel and engine"); return; }
        const std::string name = list->itemText(k).toStdString();
        list->setCurrentIndex(k);
        r.key();
        const bool heard = waitFor(20000, [&r]() { return EngineLinkPeer::received(r.engine) >= 50; });
        std::lock_guard<std::mutex> lock(r.state.mtx);
        const LinkRate rate = carrierLinkRate(linkRateInputs(r.state), 0);
        const float fc = r.state.modem.center_freq, bw = r.state.modem.signal_bw;
        uint64_t dropped = r.state.engine_status.audio_dropped_packets;
        for (uint64_t d : r.state.engine_status.stream_dropped_packets) dropped += d;
        std::printf("  %d %-32s dev %u ofdm %u fft %u cp 1/%d ps %u fc %.0f bw %.0f %s %s net %.0f\n", k,
                    name.c_str(), r.state.modem.sample_rate, r.state.ofdm.sample_rate,
                    r.state.ofdm.fft_size, static_cast<int>(1.f / cpRatio(r.state.ofdm.cyclic_prefix) + 0.5f),
                    static_cast<unsigned>(r.state.ofdm.pilot_spacing), fc, bw,
                    modulationName(r.state.ofdm.modulation), fecRateName(r.state.frame.fec_rate),
                    rate.ok ? rate.net_bps : -1.0);
        check(heard, name + ": the receiver delivers audio (refusal: '" + r.refusal.toStdString() +
                         "', notice: " + r.state.engine_status.last_notice.substr(0, 90) + ")");
        constexpr float kCenter[] = {0.f, 67000.f, 67000.f, 92000.f, 90500.f, 78250.f, 79950.f, 59500.f, 7650.f, 12000.f, 12000.f};
        check(r.refusal.isEmpty() && fc == kCenter[k], name + ": the channel is in force");
        check(dropped == 0, name + ": no audio is dropped at the transmitter (" +
                                std::to_string(dropped) + " packets)");
        check(r.state.engine_status.last_notice.find("do not fit") == std::string::npos,
              name + ": the stream fits the channel");
        check(fc - 0.5f * bw >= 299.f && fc + 0.5f * bw <= 98900.f, name + ": the band is inside 0.3 to 98.9 kHz");
        if (k <= 7) {
            const ScaBand allowed = fccScaBand(fc - 0.5f * bw);
            check(allowed.mono == (k == 7) && fc - 0.5f * bw >= allowed.low_hz + 300.0 && fc + 0.5f * bw <= allowed.high_hz - 100.0,
                  name + ": inside what the FCC leaves to subcarriers");
        }
    }
}

void refusedChannel() {
    std::printf("\n--- a 48 kHz device ---\n");
    Rig r;
    r.panel.setAvailableSampleRates({48000}, true);
    QComboBox* list = comboWith(r.panel, "SCA 67");
    for (const bool automatic : {true, false}) {
        r.state.device_rate_automatic = automatic;
        r.refusal.clear();
        list->setCurrentIndex(1);
        check(r.refusal.contains("192000"), "SCA 67 is refused and the rate is named: " + r.refusal.toStdString());
        check(list->currentIndex() == 0, "the list goes back to the entry before");
        check(r.state.ofdm.sample_rate == 48000 && r.state.modem.center_freq == 12000.f &&
              r.state.ofdm.fft_size == 256, "nothing changes");
    }
    list->setCurrentIndex(9);
    check(r.state.ofdm.sample_rate == 6000 && r.state.modem.sample_rate == 48000, "HF narrowband fits it");
}

void alarms() {
    std::printf("\n--- the signal goes ---\n");
    Rig r(20.f);
    RxPanel rx(r.state);
    if (!r.start()) { check(false, "engine"); return; }
    r.key();
    auto receiving = [&r]() {
        std::lock_guard<std::mutex> lock(r.state.mtx);
        return r.state.stats.rx_status == RxStatus::Receiving && r.state.stats.frames_ok > 20;
    };
    check(waitFor(20000, receiving), "receiving");
    spin(1000);
    r.key();
    spin(5000);
    auto look = [&r](const char* what, bool lost) {
        std::lock_guard<std::mutex> lock(r.state.mtx);
        check(r.state.alarm_status.sync_lost == lost, std::string("Sync Lost is ") + (lost ? "lit " : "out ") + what);
        check(!r.state.alarm_status.ber_high, std::string("BER High is out ") + what);
    };
    look("5 s after the signal", true);
    {
        std::lock_guard<std::mutex> lock(r.state.mtx);
        check(!std::isfinite(r.state.stats.ber_estimate), "the frame error rate has no value");
        check(!std::isfinite(r.state.stats.snr_db), "the SNR has no value");
    }
    r.key();
    check(waitFor(20000, receiving), "receiving again");
    spin(2000);
    look("after reception is back", false);
    r.key();
    spin(5000);
    { std::lock_guard<std::mutex> lock(r.state.mtx); r.state.acknowledgeAlarms(); }
    spin(1000);
    look("after Mute", false);
}

/** The alarm rule alone, on the states the engine publishes. */
void lossRule() {
    std::printf("\n--- which silences are a loss ---\n");
    AppState s;
    auto look = [&s](RxStatus rx, SyncState sync, uint64_t frames) {
        s.stats.rx_status = rx;
        s.stats.sync_state = sync;
        s.stats.frames_rx = frames;
        s.updateAlarms();
        return s.alarm_status.sync_lost;
    };
    check(!look(RxStatus::Searching, SyncState::Searching, 0), "nothing received yet: out");
    look(RxStatus::Receiving, SyncState::Locked, 40);
    check(look(RxStatus::Searching, SyncState::Searching, 44), "lost between two looks: lit");
    check(look(RxStatus::Acquiring, SyncState::Acquiring, 44), "while locking again: stays lit");
    check(!look(RxStatus::Receiving, SyncState::Locked, 50), "received again: out");
    look(RxStatus::Searching, SyncState::Locked, 50);   // Stop, or a rebuild taking the link down
    check(!look(RxStatus::Searching, SyncState::Searching, 0), "a rebuild is no loss");
}

void txSentence() {
    std::printf("\n--- what the window says when keyed ---\n");
    AppState state;
    MainWindow w(state);
    w.show();
    spin(2500);
    QPushButton* tx = w.findChild<QPushButton*>("txBtn");
    auto action = [&w](const QString& name) {
        for (QAction* a : w.findChildren<QAction*>())
            if (a->text() == name) { a->trigger(); return; }
        check(false, "action " + name.toStdString());
    };
    auto said = [&w]() { return w.statusBar()->currentMessage(); };
    action("Stop engine");
    spin(800);
    tx->click();
    spin(800);
    check(said().contains("stopped") && !said().contains("transmitting"),
          "engine stopped: " + said().toStdString());
    check(tx->text().contains("NOT SENT"), "engine stopped: the button reads " + tx->text().toStdString());
    check(tx->toolTip().contains("stopped"), "engine stopped: the button's tip gives the reason");
    action("Start engine");
    bool ok = waitFor(20000, [&]() { return said().contains("transmitting") && tx->text() == "TX   ON"; });
    check(ok, "engine running: " + said().toStdString() + " / " + tx->text().toStdString());
    QComboBox* fec = comboWith(w, "2/5");
    if (!fec) { check(false, "code rate list"); return; }
    fec->setCurrentIndex(fec->findText("2/5", Qt::MatchStartsWith));
    ok = waitFor(8000, [&]() { return tx->text().contains("NOT SENT") && said().contains("nothing is sent"); });
    check(ok, "a pair that is no mode: " + said().toStdString() + " / " + tx->text().toStdString());
    tx->click();
    spin(500);
    check(tx->text() == "TX  OFF" && said().contains("TX OFF"), "unkeyed: " + said().toStdString());
    w.close();
}

void logTimes() {
    std::printf("\n--- alarm log times ---\n");
    AppState state;
    AlarmPanel panel(state);
    state.alarm_log.push_back({AlarmEvent::Type::SYNC_LOST, 0.f,
                               AlarmEvent::Clock::now() - std::chrono::hours(2), true});
    ++state.alarm_log_revision;
    panel.onAlarmsUpdated(AlarmStatus{});
    QListWidget* list = panel.findChild<QListWidget*>();
    const QString text = list->count() > 0 ? list->item(0)->text() : QString();
    const QRegularExpressionMatch m = QRegularExpression("^(\\d\\d:\\d\\d:\\d\\d) ").match(text);
    const int ago = m.hasMatch()
        ? (QTime::fromString(m.captured(1), "HH:mm:ss").secsTo(QTime::currentTime()) + 86400) % 86400 : -1;
    check(ago >= 7199 && ago <= 7203, "the entry gives the time of day: " + text.toStdString());
}

void recording() {
    std::printf("\n--- a recording that cannot start ---\n");
    AppState state;
    DataBridge bridge(state);
    AudioEngine engine(state, bridge);
    StreamPanel panel(state);
    panel.setEngine(&engine);
    QString said;
    QObject::connect(&panel, &StreamPanel::notice, [&said](const QString& s) { said = s; });
    const QString bad = QDir::currentPath() + "/no_such_folder/a.wav";
    check(!panel.recordStreamTo(0, bad), "a file in a folder that is not there is not recorded");
    check(said.contains("not being recorded") && said.contains("a.wav"), "and the window says why: " + said.toStdString());
}

void channelList() {
    std::printf("\n--- the list and the carrier ---\n");
    Rig r;
    QComboBox* list = comboWith(r.panel, "SCA 67");
    QComboBox* cp = comboWith(r.panel, "1/32");
    if (!list || !cp) { check(false, "lists"); return; }
    auto center = [&r]() {
        std::lock_guard<std::mutex> lock(r.state.mtx);
        return r.state.modem.center_freq;
    };
    list->setCurrentIndex(1);
    emit list->activated(1);
    check(list->currentIndex() == 1 && center() == 67000.f, "a channel is picked");
    {
        std::lock_guard<std::mutex> lock(r.state.mtx);
        r.state.ofdm.modulation = Modulation::BPSK;
        r.state.frame.fec_rate = FECRate::Rate_1_4;
    }
    r.panel.refreshFromState();
    check(list->currentIndex() == 1, "another mode leaves the channel named");
    emit list->activated(1);
    {
        std::lock_guard<std::mutex> lock(r.state.mtx);
        check(r.state.ofdm.modulation != Modulation::BPSK, "picking the channel shown sets it again");
    }
    {
        std::lock_guard<std::mutex> lock(r.state.mtx);
        r.state.modem.center_freq = 12000.f;
    }
    r.panel.refreshFromState();
    check(list->currentIndex() == 0, "a carrier moved elsewhere reads Custom: " + list->currentText().toStdString());
    list->setCurrentIndex(1);
    emit list->activated(1);
    check(center() == 67000.f, "and picking the channel again sets it");
    cp->setCurrentIndex(cp->findText("1/32", Qt::MatchStartsWith));
    check(list->currentIndex() == 0, "a prefix changed on the panel reads Custom: " + list->currentText().toStdString());
}

void twoStreams() {
    std::printf("\n--- a channel and its streams ---\n");
    for (const int streams : {2, 4}) {
        Rig r;
        QComboBox* list = comboWith(r.panel, "SCA 67");
        if (!list) { check(false, "list"); return; }
        {
            std::lock_guard<std::mutex> lock(r.state.mtx);
            for (int i = 0; i < streams; ++i) r.state.stream_configs[i].enabled = true;
        }
        list->setCurrentIndex(list->findText(streams == 2 ? "SCA 92" : "HF Narrowband", Qt::MatchStartsWith));
        std::lock_guard<std::mutex> lock(r.state.mtx);
        const LinkRate rate = carrierLinkRate(linkRateInputs(r.state), 0);
        if (streams == 2)
            check(rate.ok && rate.net_bps >= 12000.0,
                  "the mode carries both streams: " + std::to_string(rate.net_bps));
        else
            check(r.note.contains("No mode") && r.note.contains("4 streams"),
                  "no mode carries four, and the note says so: " + r.note.toStdString());
    }
}

void txReasons() {
    std::printf("\n--- the reason given ---\n");
    AppState state;
    MainWindow w(state);
    w.show();
    spin(2500);
    QPushButton* tx = w.findChild<QPushButton*>("txBtn");
    auto action = [&w](const QString& name) {
        for (QAction* a : w.findChildren<QAction*>())
            if (a->text() == name) { a->trigger(); return; }
        check(false, "action " + name.toStdString());
    };
    auto said = [&w]() { return w.statusBar()->currentMessage(); };
    action("Stop engine");
    spin(800);
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        state.ofdm.modulation = Modulation::QPSK;   // whatever the last session left
        state.frame.fec_rate = FECRate::Rate_1_2;
        state.frame.layered_mode = 5;   // names no layered mode: refused
    }
    // Another notice of the engine may follow the refusal in the status bar.
    QString refusal;
    const auto heard = QObject::connect(w.statusBar(), &QStatusBar::messageChanged, &w,
                                        [&refusal](const QString& m) { if (m.contains("not a mode")) refusal = m; });
    action("Start engine");
    tx->click();
    // With no device to open the engine can be up already: then the true refusal.
    check((said().contains("starting") || said().contains("not a mode")) && !said().contains("stopped"),
          "while it starts: " + said().toStdString());
    const bool told = waitFor(5000, [&]() {
        return !refusal.isEmpty() && tx->text().contains("NOT SENT") &&
               tx->toolTip().contains("not a mode");
    });
    QObject::disconnect(heard);
    check(told, "a mode the table lacks: " + refusal.toStdString() + " / " + tx->toolTip().toStdString());
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        const LinkRate rate = carrierLinkRate(linkRateInputs(state), 0);
        check(!rate.ok && rate.refusal.find("not a mode") != std::string::npos,
              "the readouts' rate refuses it too: " + rate.refusal);
    }
    action("Stop engine");
    spin(800);
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        state.frame.layered_mode = 0;
        // Frames of more than 10 s.
        state.ofdm.fft_size = 8192;
        state.ofdm.target_bw_hz = 330.f;
        state.modem.signal_bw = 330.f;
        const LinkRate rate = carrierLinkRate(linkRateInputs(state), 0);
        check(rate.ok, "the long frames can run: " + rate.refusal);
    }
    action("Start engine");
    const bool on_air = waitFor(40000, [&]() { return tx->text() == "TX   ON" && said().contains("transmitting"); });
    check(on_air, "long frames are sent: " + said().toStdString());
    bool clean = true;
    QElapsedTimer t;
    t.start();
    while (t.elapsed() < 26000) {
        spin(100);
        if (tx->text().contains("NOT SENT")) clean = false;
    }
    check(clean, "no NOT SENT between long frames");
    w.close();
}

void presetNames() {
    std::printf("\n--- preset names and numbers ---\n");
    const auto times = [](const char* c, int n) {
        std::string s;
        for (int i = 0; i < n; ++i) s += c;
        return s;
    };
    PresetConfig p;
    p.setName(times("\xD0\xAF", 40).c_str());
    check(p.getName() == times("\xD0\xAF", 31), "two-byte letters are cut between letters");
    p.setName(times("\xE2\x82\xAC", 31).c_str());
    check(p.getName() == times("\xE2\x82\xAC", 21), "three-byte letters are cut between letters");
    AppState state;
    PresetDialog d(state);
    QLineEdit* name = nullptr;
    QSpinBox* slot = d.findChild<QSpinBox*>();
    for (QLineEdit* e : d.findChildren<QLineEdit*>())
        if (!e->placeholderText().isEmpty()) name = e;
    QTableWidget* table = d.findChild<QTableWidget*>();
    if (!name || !slot || !table) { check(false, "dialog widgets"); return; }
    name->setText(QString::fromUtf8(times("\xD0\xAF", 40).c_str()));
    check(name->text().toUtf8().size() == 62, "the field is limited by bytes: " +
                                                  std::to_string(name->text().toUtf8().size()));
    check(table->item(0, 0)->text() == "1", "the table counts from 1");
    check(slot->minimum() == 1 && slot->maximum() == static_cast<int>(NUM_PRESETS), "so does the slot field");
    slot->setValue(3);
    name->setText("third");
    for (QPushButton* b : d.findChildren<QPushButton*>())
        if (b->text() == "Save Here") b->click();
    check(state.presets[2].valid && state.presets[2].getName() == "third", "slot 3 is the third row");
}

void range() {
    std::printf("\n--- a range there is none of ---\n");
    AppState state;
    LinkBudgetPanel panel(state);
    const auto spins = panel.findChildren<QDoubleSpinBox*>();
    QComboBox* terrain = comboWith(panel, "Free Space");
    if (spins.size() < 4 || !terrain) { check(false, "panel widgets"); return; }
    auto shown = [&panel]() {
        for (QLabel* l : panel.findChildren<QLabel*>())
            if (l->text().endsWith(" km") && !l->text().contains("@")) return l->text();
        return QString();
    };
    spins[0]->setValue(0.001);
    spins[1]->setValue(-30.0);
    spins[2]->setValue(-30.0);
    spins[3]->setValue(20.0);
    terrain->setCurrentIndex(4);
    panel.recompute();
    check(shown() == "under 0.05 km", "no budget: " + shown().toStdString());
    spins[0]->setValue(100000.0);
    spins[1]->setValue(30.0);
    spins[2]->setValue(30.0);
    spins[3]->setValue(0.0);
    terrain->setCurrentIndex(0);
    panel.recompute();
    check(shown() == "over 500 km", "beyond the search: " + shown().toStdString());
}

void protectedFile() {
    std::printf("\n--- a write-protected file ---\n");
    const QString dir = QDir::currentPath() + "/gui_repair_readonly";
    QDir().mkpath(dir);
    const QString path = dir + "/ro.json";
    QFile::setPermissions(path, QFile::ReadOwner | QFile::WriteOwner);
    QFile::remove(path);
    AppState state;
    std::string err;
    check(saveConfigToFile(state, path.toStdString(), &err), "written: " + err);
    auto bytes = [&path]() {
        QFile f(path);
        return f.open(QIODevice::ReadOnly) ? f.readAll() : QByteArray();
    };
    const QByteArray before = bytes();
    QFile::setPermissions(path, QFile::ReadOwner);
    state.modem.rx_gain_db = 3.f;
    check(!saveConfigToFile(state, path.toStdString(), &err), "the save fails");
    check(err.find("write-protected") != std::string::npos, "with a sentence: " + err);
    check(bytes() == before, "the file is unchanged");
    check(QDir(dir).entryList(QDir::Files).size() == 1, "no extra file stays behind");
    QFile::setPermissions(path, QFile::ReadOwner | QFile::WriteOwner);
    QDir(dir).removeRecursively();
}

void configFiles() {
    std::printf("\n--- configuration files and the state lock ---\n");
    AppState state;
    MainWindow w(state);
    spin(500);
    int io = 0, free_lock = 0;
    w.test_before_disk_ = [&]() {
        ++io;
        std::thread other([&]() {
            if (state.mtx.try_lock()) { ++free_lock; state.mtx.unlock(); }
        });
        other.join();
    };
    const QString path = QDir::currentPath() + "/gui_repair_config.json";
    { std::lock_guard<std::mutex> lock(state.mtx); state.modem.rx_gain_db = 7.5f; }
    check(w.saveConfigTo(path), "saved");
    { std::lock_guard<std::mutex> lock(state.mtx); state.modem.rx_gain_db = 1.f; state.tx_enabled = true; }
    check(w.loadConfigFrom(path), "loaded");
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        check(state.modem.rx_gain_db == 7.5f && !state.tx_enabled, "the file's values are in force, transmit off");
    }
    check(io == 2 && free_lock == 2, "the state lock is free while the disk is used");
    QFile::remove(path);
    w.close();
}

} // namespace

void stereo() {
    std::printf("\n--- stereo on two layers ---\n");
    AppState state;
    MainWindow w(state);
    w.show();
    spin(500);
    for (QAction* a : w.findChildren<QAction*>())
        if (a->text() == "Stop engine") a->trigger();
    spin(800);
    TxPanel* tx = w.findChild<TxPanel*>();
    check(tx != nullptr, "the transmit panel");
    if (!tx) return;
    const auto plain = [&state]() {
        std::lock_guard<std::mutex> lock(state.mtx);
        state.ofdm = OFDMParams{};
        state.frame = FrameParams{};
        state.modem.center_freq = ModemConfig{}.center_freq;
        state.modem.signal_bw = ModemConfig{}.signal_bw;
        state.plan1.reset();
        state.carrier2.enabled = false;
    };
    plain();
    tx->refreshFromState();
    QPushButton* button = tx->findChild<QPushButton*>("stereoBtn");
    QLabel* status = tx->findChild<QLabel*>("stereo_status");
    QComboBox* mod = comboWith(*tx, "QPSK");
    check(button && status && mod, "the button, its line, and the Modulation box");
    if (!button || !status || !mod) return;
    check(status->text() == "Two layers: off" && mod->isEnabled(), "off at first: " + status->text().toStdString());

    const auto open = [&w, button]() -> StereoDialog* {
        button->click();
        spin(100);
        for (StereoDialog* d : w.findChildren<StereoDialog*>())
            if (d->isVisible()) return d;
        return nullptr;
    };
    StereoDialog* d = open();
    check(d != nullptr, "the button opens the dialog");
    if (!d) return;
    QTreeWidget* list = d->findChild<QTreeWidget*>("stereo_modes");
    QCheckBox* on = d->findChild<QCheckBox*>("stereo_enable");
    check(list && list->topLevelItemCount() == 12, "twelve modes are listed");
    if (!list || !on) return;
    check(!on->isChecked() && d->selectedMode() == 0, "off is what is set");
    on->setChecked(true);
    const uint8_t chosen = d->selectedMode();
    check(chosen >= kLinkModeLayeredFrom && list->currentItem() && !list->currentItem()->isDisabled(),
          "a mode that fits is proposed: " + std::to_string(chosen));
    d->accept();
    spin(200);
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        check(state.frame.layered_mode == chosen, "OK sets carrier 1's stereo mode");
        check(state.stream_configs[0].channels == 2, "and its stream to two channels");
    }
    LinkBudgetPanel* budget = w.findChild<LinkBudgetPanel*>();
    check(budget != nullptr, "the link budget");
    if (!budget) return;
    budget->recompute();
    QWidget* layers = budget->findChild<QWidget*>("budget_layers");
    QLabel* reach = budget->findChild<QLabel*>("budget_reach");
    check(layers && reach && !layers->isHidden() && reach->text().startsWith("Stereo to ") &&
              reach->text().contains(", mono to "),
          "two ranges: " + (reach ? reach->text().toStdString() : std::string()));
    // The constellation draws the received mode's points.
    if (ConstellationWidget* view = w.findChild<ConstellationWidget*>()) {
        {
            std::lock_guard<std::mutex> lock(state.mtx);
            state.stats.layered = true;
            state.stats.rx_mode = chosen;
        }
        check(!view->grab().isNull(), "the constellation paints a stereo mode");
        std::lock_guard<std::mutex> lock(state.mtx);
        state.stats.layered = false;
    }
    check(!mod->isEnabled() && button->property("active").toBool(), "the button is lit and Modulation is off");
    check(status->text().startsWith("Stereo: Mid ") && status->text().contains(" + Side ") &&
              status->text().endsWith(" kb/s"),
          "the line gives both rates: " + status->text().toStdString());
    d = open();
    check(d != nullptr, "it opens again");
    if (!d) return;
    d->findChild<QCheckBox*>("stereo_enable")->setChecked(false);
    d->accept();
    spin(200);
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        check(state.frame.layered_mode == 0, "switching off clears it");
    }
    check(mod->isEnabled() && status->text() == "Two layers: off", "Modulation is back");

    // The budget puts one layer and two on the same ground: Mid costs more
    // than its code alone.
    const auto needs = [&state, budget](FECRate rate, uint8_t layered) {
        {
            std::lock_guard<std::mutex> lock(state.mtx);
            state.ofdm.modulation = Modulation::QPSK;
            state.frame.fec_rate = rate;
            state.frame.layered_mode = layered;
        }
        budget->recompute();
        for (const QLabel* l : budget->findChildren<QLabel*>())
            if (l->text().contains(" + OFDM ")) return l->text().section(' ', 0, 0).toDouble();
        return std::nan("");
    };
    for (size_t i = 0; i < kLinkModeLayeredCount; ++i) {
        const uint8_t mode = static_cast<uint8_t>(kLinkModeLayeredFrom + i);
        const FECRate rate = linkMode(linkMode(mode)->hp_mode)->rate;
        const double one = needs(rate, 0), two = needs(rate, mode);
        check(two > one, linkModeName(mode) + ": Mid needs " + std::to_string(two) + " dB, alone " +
                             std::to_string(one));
    }
    plain();

    // The preamble's length is that of the stereo mode, not of the pair it replaces.
    {
        OFDMParams o;
        o.modulation = Modulation::QAM64;
        FrameParams f;
        f.fec_rate = FECRate::Rate_2_3;
        unsigned pair = 0, layered = 0;
        for (float bw = 10000.f; bw >= 3000.f && layered <= pair; bw -= 250.f) {
            o.target_bw_hz = bw;
            f.layered_mode = 0;
            pair = derivedLongSyms(o, f);
            f.layered_mode = kLinkModeLayeredFrom;
            layered = derivedLongSyms(o, f);
        }
        check(layered == preambleLongSymsOfPlan(o, {uint8_t{kLinkModeLayeredFrom}}, f) && layered > pair,
              "preamble: " + std::to_string(layered) + " long symbols, the pair " + std::to_string(pair));
    }

    // A mode that fits the channel but is too slow for voice is refused by the
    // engine, and the line says so.
    {
        bool found = false;
        for (float bw = 3000.f; bw <= 16000.f && !found; bw += 250.f) {
            LinkRateInputs in;
            {
                std::lock_guard<std::mutex> lock(state.mtx);
                state.ofdm.target_bw_hz = state.modem.signal_bw = bw;
                state.frame.layered_mode = kLinkModeLayeredFrom;
                in = linkRateInputs(state);
            }
            CarrierLinkConfig cfg;
            found = carrierLinkRate(in, 0, &cfg).ok &&
                    carrierLayeredVoice(cfg, kLinkModeLayeredFrom).fit != CarrierVoiceFit::Fits;
        }
        check(found, "a channel on which the slowest stereo mode runs without voice");
        tx->refreshFromState();
        check(status->text() == "Stereo: on, but this carrier cannot run it" && !status->toolTip().isEmpty(),
              "too slow for voice: " + status->toolTip().toStdString());
    }
    plain();
    tx->refreshFromState();

    // An open dialog follows a preset or a file.
    d = open();
    check(d && d->selectedMode() == 0, "the dialog is open, off");
    if (!d) return;
    list = d->findChild<QTreeWidget*>("stereo_modes");
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        state.frame.layered_mode = 60;
    }
    tx->refreshFromState();
    check(d->selectedMode() == 60, "it shows the mode that was loaded: " + std::to_string(d->selectedMode()));
    const QString wide = list->topLevelItem(0)->text(3);
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        state.frame.layered_mode = 0;
        state.ofdm.target_bw_hz = state.modem.signal_bw = 10000.f;
    }
    tx->refreshFromState();
    check(d->selectedMode() == 0 && list->topLevelItem(0)->text(3) != wide,
          "and off again, with the figures of the new channel: " + wide.toStdString() + ", " +
              list->topLevelItem(0)->text(3).toStdString());
    d->reject();
    spin(100);
    plain();

    // A channel too narrow for any of the twelve: each is shown with the reason.
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        state.ofdm.fft_size = 512;
        state.ofdm.target_bw_hz = 2300.f;
        state.modem.signal_bw = 2300.f;
        state.modem.center_freq = 1650.f;
    }
    tx->refreshFromState();
    d = open();
    check(d != nullptr, "the dialog opens on a narrow channel");
    if (!d) return;
    list = d->findChild<QTreeWidget*>("stereo_modes");
    int usable = 0, with_reason = 0;
    for (int i = 0; i < list->topLevelItemCount(); ++i) {
        usable += list->topLevelItem(i)->isDisabled() ? 0 : 1;
        with_reason += list->topLevelItem(i)->toolTip(0).isEmpty() ? 0 : 1;
    }
    QLabel* none = d->findChild<QLabel*>("stereo_none");
    check(usable == 0 && with_reason == 12, "no mode fits, and each says why");
    check(none && !none->text().isEmpty() && !d->findChild<QCheckBox*>("stereo_enable")->isEnabled(),
          "one line says why, and stereo cannot be switched on: " + none->text().toStdString());
    d->reject();
    spin(100);

    // The Info panel's layer block follows what is received.
    InfoPanel* info = w.findChild<InfoPanel*>();
    check(info != nullptr, "the Info panel");
    if (!info) return;
    QWidget* box = info->findChild<QWidget*>("layer_box");
    QLabel* badge = info->findChild<QLabel*>("layer_badge");
    QLabel* mid = info->findChild<QLabel*>("mid_layer");
    QLabel* side = info->findChild<QLabel*>("side_layer");
    check(box && badge && mid && side, "the layer block");
    if (!box || !badge || !mid || !side) return;
    info->refreshLive();
    check(box->isHidden(), "hidden while no layered mode is received");
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        state.stats.layered = true;
        state.stats.layer_codewords[0] = 200;
        state.stats.layer_codewords_bad[0] = 1;
        state.stats.layer_margin_db[0] = 6.3f;
        state.stats.layer_codewords[1] = 100;
        state.stats.layer_codewords_bad[1] = 25;
        state.stats.layer_margin_db[1] = -1.5f;
        state.stream_audio[0] = StreamImage{};
        state.stream_audio[0].kind = StreamAudio::Stereo;
    }
    info->refreshLive();
    check(!box->isHidden() && badge->text() == "Stereo", "shown, and it says Stereo: " + badge->text().toStdString());
    check(mid->text().contains("200 codewords") && mid->text().contains("0.5 % lost") &&
              mid->text().contains("+6.3 dB"),
          "Mid's figures: " + mid->text().toStdString());
    check(side->text().contains("25.0 % lost") && side->text().contains("-1.5 dB"),
          "Side's figures: " + side->text().toStdString());
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        state.stats.stereo_too_weak = true;
        state.stream_audio[0].kind = StreamAudio::MonoSynthesized;
    }
    info->refreshLive();
    check(badge->text().startsWith("Mono (width synthesized)") && badge->text().contains("too weak"),
          "a weak Side is told: " + badge->text().toStdString());
}

/** The entry "<n>: ..." of the Presets menu. */
void presetFromMenu(MainWindow& w, int slot) {
    for (QAction* top : w.menuBar()->actions()) {
        if (top->text() != "Presets") continue;
        QMetaObject::invokeMethod(top->menu(), "aboutToShow");
        for (QAction* a : top->menu()->actions())
            if (a->text().startsWith(QString("%1: ").arg(slot + 1))) { a->trigger(); return; }
    }
    check(false, "menu entry of preset " + std::to_string(slot + 1));
}

void presetsLoaded() {
    std::printf("\n--- loading a preset ---\n");
    AppState state;
    MainWindow w(state);
    w.show();
    spin(500);
    for (QAction* a : w.findChildren<QAction*>())
        if (a->text() == "Stop engine") a->trigger();
    spin(800);
    QLabel* budget = w.findChild<QLabel*>("lb_net_rate");
    check(budget != nullptr, "the link budget's rate");
    if (!budget) return;
    const auto rateNow = [&state]() {
        std::lock_guard<std::mutex> lock(state.mtx);
        return linkRateInputs(state);
    };
    const auto kbps = [](const QString& s) { return s.split(' ').value(0).toDouble() * (s.contains("Mbps") ? 1e3 : 1.0); };
    std::vector<int> filled;
    for (int i = 0; i < static_cast<int>(NUM_PRESETS); ++i)
        if (state.presets[static_cast<size_t>(i)].valid) filled.push_back(i);
    const auto alone = [&state]() {
        std::lock_guard<std::mutex> lock(state.mtx);
        state.carrier2 = CarrierState{};
        state.papr_reserve_fraction = 0.f;
        state.frame.profile_long_syms = 0;
        for (size_t i = 0; i < MAX_STREAMS; ++i) state.stream_configs[i].enabled = i == 0;
        state.applyPreset(1);
    };
    alone();
    std::string stale;
    for (const int i : filled) {
        presetFromMenu(w, i);
        const LinkRate r = carrierLinkRate(rateNow(), 0);
        if (state.active_preset_slot != i || !r.ok || std::fabs(kbps(budget->text()) - r.net_bps / 1e3) > 0.06 + 0.006 * r.net_bps / 1e3)
            stale += " " + std::to_string(i + 1) + " (" + budget->text().toStdString() + ")";
    }
    check(filled.size() >= 10 && stale.empty(), "the link budget shows the preset loaded:" + stale);

    // A second carrier on the air: a preset either runs beside it or changes nothing.
    int loaded = 0, refused = 0;
    std::string wrong, last;
    for (const int i : filled) {
        alone();
        {
            std::lock_guard<std::mutex> lock(state.mtx);
            state.modem.sample_rate = 96000;
            state.carrier2.enabled = true;
            state.carrier2.ofdm = state.ofdm;
            state.carrier2.frame = state.frame;
            state.carrier2.center_hz = 36500.0;
            state.carrier2.ofdm.target_bw_hz = 16000.f;
            state.carrier2.stream_mask = 2;
            state.stream_configs[1].enabled = true;
        }
        if (i == filled.front()) {
            const LinkRate r = carrierLinkRate(rateNow(), 0);
            check(r.ok, "the two carriers can run: " + r.refusal);
        }
        PresetDialog dialog(state, &w);
        QTableWidget* table = dialog.findChild<QTableWidget*>();
        const bool offered = table && table->item(i, 4)->text() != "\u2014";
        const std::string before = [&state]() { std::lock_guard<std::mutex> lock(state.mtx); return serializeConfig(state); }();
        w.statusBar()->clearMessage();
        presetFromMenu(w, i);
        const bool taken = state.active_preset_slot == i && w.statusBar()->currentMessage().isEmpty();
        const LinkRate r = carrierLinkRate(rateNow(), 0);
        const std::string after = [&state]() { std::lock_guard<std::mutex> lock(state.mtx); return serializeConfig(state); }();
        const bool told = w.statusBar()->currentMessage().startsWith(QString("Preset %1 not applied: ").arg(i + 1));
        (told ? refused : loaded)++;
        if (told) last = w.statusBar()->currentMessage().toStdString();
        if (!r.ok || offered == told || (told && after != before) || (!told && !taken)) wrong += " " + std::to_string(i + 1);
    }
    std::printf("  beside carrier 2: %d loaded, %d refused; %s\n", loaded, refused, last.c_str());
    check(loaded > 0 && refused > 0 && wrong.empty(), "a preset runs beside carrier 2 or changes nothing, as the list says:" + wrong);
    {
        // What cannot run anyway may be replaced.
        std::lock_guard<std::mutex> lock(state.mtx);
        state.frame.layered_mode = 5;
    }
    check(loadPreset(state, 0).empty() && state.active_preset_slot == 0, "settings that cannot run are replaced by any preset");
    check(!loadPreset(state, -1).empty(), "no such slot");
    w.close();
}

/** The names a station sends, the station a listener reads, and a stream turned off. */
void serviceFields() {
    std::printf("\n--- station and stream names ---\n");
    AppState state;
    MainWindow w(state);
    QLineEdit* station = w.findChild<QLineEdit*>("stationName");
    QLineEdit* stream = w.findChild<QLineEdit*>("streamName2");
    RxPanel* rx = w.findChild<RxPanel*>();
    StreamPanel* streams = w.findChild<StreamPanel*>();
    if (!station || !stream || !rx || !streams) { check(false, "the fields are there"); return; }

    auto typed = [](QLineEdit* e, const QString& text) {
        e->setText(text);
        QMetaObject::invokeMethod(e, "editingFinished");
    };
    typed(station, "  Hill\atop  ");
    typed(stream, QString(31, QChar(0x00FC)));
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        check(std::string(state.station_name) == "Hilltop", "the station's name is taken, cleaned");
        check(std::string(state.stream_configs[2].name).size() == 30, "a long name is cut between characters");
    }
    check(station->text() == "Hilltop" && stream->text() == QString(15, QChar(0x00FC)),
          "and the fields show what goes out");
    typed(station, "");
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        check(state.station_name[0] == '\0', "a name can be taken away");
        std::snprintf(state.station_name, sizeof state.station_name, "%s", "From a file");
    }
    streams->refreshFromState();
    check(station->text() == "From a file", "a loaded name is shown");

    QLabel* who = rx->findChild<QLabel*>("rxStationName");
    QCheckBox* one = rx->findChild<QCheckBox*>("rxStream1");
    QCheckBox* two = rx->findChild<QCheckBox*>("rxStream2");
    QCheckBox* four = rx->findChild<QCheckBox*>("rxStream4");
    QLabel* about = rx->findChild<QLabel*>("rxStreamAbout2");
    if (!who || !one || !two || !four || !about) { check(false, "the received station is there"); return; }
    ServiceDescriptor heard;
    heard.station = "<b>Hill</b> Radio";
    ServiceStream a;
    a.id = 2;
    a.form = ServiceForm::Stereo;
    a.name = "News & Weather";
    ServiceStream b;
    b.id = 4;
    heard.streams = {a, b};
    auto publish = [&](bool on) {
        {
            std::lock_guard<std::mutex> lock(state.mtx);
            state.service_heard[0].heard = on;
            state.service_heard[0].station = on ? heard : ServiceDescriptor{};
        }
        rx->onStatsUpdated(ModemStats{});
    };
    publish(true);
    check(who->text() == "<b>Hill</b> Radio" && who->textFormat() == Qt::PlainText &&
              about->textFormat() == Qt::PlainText, "the station's name is shown as plain text");
    check(two->isVisibleTo(rx) && two->isChecked() && two->text() == "News && Weather", "stream 2 by its name");
    check(four->isVisibleTo(rx) && four->text() == "Stream 4" && !one->isVisibleTo(rx),
          "one without a name by its number, and no others");
    check(about->text() == QString::fromStdString(serviceStreamText(a)), "with what is said of it");

    two->click();
    publish(true);
    auto offMask = [&state]() {
        std::lock_guard<std::mutex> lock(state.mtx);
        return state.rx_streams_off;
    };
    check(!two->isChecked() && offMask() == (1u << 2), "a stream is turned off, and stays off");
    publish(false);
    check(two->isVisibleTo(rx) && !two->isChecked() && about->text() == "not announced" && !four->isVisibleTo(rx),
          "without a station the stream that is off can still be turned on");
    publish(true);
    check(!two->isChecked() && offMask() == (1u << 2), "it is still off when the station is back");
    two->click();
    check(offMask() == 0u, "and on again");
}

// A window that an earlier case closed saved its session; the next one would load it over `state`.
void forgetSession() {
    QDir(QDir::currentPath() + "/gui_repair_settings").removeRecursively();
    QDir().mkpath(QDir::currentPath() + "/gui_repair_settings");
}

// A name typed while the station is on the air, or while it only listens, interrupts nothing; nor
// does turning a heard stream off and on.
void namesOnAir() {
    std::printf("\n--- names typed on the air ---\n");
    for (const bool routed : {false, true}) {
        const std::string how = routed ? "with routing: " : "without routing: ";
        AppState state;
        if (routed) state.routing.capture_channels = state.routing.playback_channels = 2;
        forgetSession();
        MainWindow w(state);
        w.show();
        QPushButton* tx = w.findChild<QPushButton*>("txBtn");
        QLineEdit* station = w.findChild<QLineEdit*>("stationName");
        QLineEdit* stream = w.findChild<QLineEdit*>("streamName0");
        StreamPanel* streams = w.findChild<StreamPanel*>();
        QLabel* who = w.findChild<QLabel*>("rxStationName");
        QCheckBox* heard = w.findChild<QCheckBox*>("rxStream0");
        if (!tx || !station || !stream || !streams || !who || !heard) {
            check(false, how + "the fields are there");
            return;
        }
        int rebuilds = 0;
        QObject::connect(streams, &StreamPanel::streamConfigChanged, [&rebuilds]() { ++rebuilds; });
        auto typed = [](QLineEdit* e, const QString& text) {
            e->setText(text);
            QMetaObject::invokeMethod(e, "editingFinished");
        };
        auto count = [&state](uint64_t ModemStats::* what) {
            std::lock_guard<std::mutex> lock(state.mtx);
            return state.stats.*what;
        };
        // A rebuild starts the counts anew.
        auto runsOn = [&](uint64_t ModemStats::* what, uint64_t before) {
            bool on = true;
            for (int i = 0; i < 15; ++i) {
                spin(100);
                on = on && count(what) >= before;
            }
            return on;
        };
        spin(2500);
        tx->click();
        check(waitFor(30000, [&]() { return count(&ModemStats::frames_ok) >= 8; }), how + "on the air");
        const uint64_t sent = count(&ModemStats::frames_tx), got = count(&ModemStats::frames_ok);
        typed(station, "Hilltop");
        typed(stream, "News");
        check(runsOn(&ModemStats::frames_tx, sent) && count(&ModemStats::frames_ok) >= got,
              how + "sending goes on through a new name");
        check(waitFor(20000, [&]() { return who->text() == "Hilltop"; }),
              how + "and the name goes out: " + who->text().toStdString());
        const uint64_t before_box = count(&ModemStats::frames_tx);
        heard->click();
        check(runsOn(&ModemStats::frames_tx, before_box), how + "a heard stream turned off interrupts nothing");
        heard->click();
        check(runsOn(&ModemStats::frames_tx, before_box), how + "nor turned on again");

        tx->click();
        spin(300);
        const uint64_t listened = count(&ModemStats::frames_ok);
        typed(station, "Valley");
        check(listened > 0 && runsOn(&ModemStats::frames_ok, listened), how + "listening goes on through a new name");
        check(rebuilds == 0, how + "no name asks for a rebuild");
    }
}

// Two carriers of which only one can send: the button reads on, and its tip names the silent one.
void oneCarrierSends() {
    std::printf("\n--- one carrier of two sends ---\n");
    // Which of the streams 0 (carrier 1) and 1 (carrier 2) are enabled.
    auto look = [](bool first, bool second, int ms) {
        AppState state;
        state.modem.center_freq = 5500.f;
        state.modem.signal_bw = state.ofdm.target_bw_hz = 5000.f;
        state.ofdm.fft_size = 512;
        state.ofdm.pilot_spacing = 4;
        state.ofdm.cyclic_prefix = CyclicPrefix::CP_1_4;
        state.ofdm.modulation = Modulation::QAM64;
        state.frame.fec_rate = FECRate::Rate_3_4;
        state.carrier2.enabled = true;
        state.carrier2.ofdm = state.ofdm;
        state.carrier2.frame = state.frame;
        state.carrier2.center_hz = 19000.0;
        state.carrier2.stream_mask = 1u << 1;
        state.stream_configs[1] = state.stream_configs[0];
        state.stream_configs[0].enabled = first;
        state.stream_configs[1].enabled = second;
        forgetSession();
        MainWindow w(state);
        w.show();
        spin(2500);
        QPushButton* tx = w.findChild<QPushButton*>("txBtn");
        tx->click();
        spin(ms);
        uint64_t one = 0, two = 0;
        {
            std::lock_guard<std::mutex> lock(state.mtx);
            one = state.stats.frames_tx;
            two = state.engine_status.carrier2.stats.frames_tx;
        }
        std::printf("    %llu and %llu frames; \"%s\": %s\n", static_cast<unsigned long long>(one),
                    static_cast<unsigned long long>(two), tx->text().toStdString().c_str(),
                    tx->toolTip().toStdString().c_str());
        return std::make_tuple(tx->text(), tx->toolTip(), one, two);
    };
    // Longer than the button waits for a frame before it says that none went out.
    auto [text, tip, one, two] = look(false, true, 14000);
    check(one == 0 && two > 0 && text == "TX   ON", "carrier 2 alone is on the air, and the button says so");
    check(tip.startsWith("Carrier 1 sends nothing: it has no enabled stream."), "the tip names carrier 1");
    std::tie(text, tip, one, two) = look(true, false, 4000);
    check(one > 0 && two == 0 && text == "TX   ON", "carrier 1 alone is on the air");
    check(tip.startsWith("Carrier 2 sends nothing: it has no enabled stream."), "the tip names carrier 2");
    std::tie(text, tip, one, two) = look(false, false, 4000);
    check(one == 0 && two == 0 && text.contains("NOT SENT") && tip.contains("neither carrier has an enabled stream"),
          "with no stream on either, nothing is sent and the tip says why");
}

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    app.setApplicationName("Groundwave");
    app.setOrganizationName("Groundwave");
    // A scratch settings store beside the working directory, never the user's.
    const QString root = QDir::currentPath() + "/gui_repair_settings";
    QDir(root).removeRecursively();
    QDir().mkpath(root);
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, root);

    const std::string only = argc > 1 ? argv[1] : "";
    const std::pair<const char*, void (*)()> cases[] = {
        {"channels", channels}, {"refused", refusedChannel}, {"alarms", alarms}, {"loss", lossRule}, {"tx", txSentence},
        {"log", logTimes}, {"record", recording}, {"config", configFiles},
        {"list", channelList}, {"streams", twoStreams}, {"why", txReasons}, {"names", presetNames},
        {"range", range}, {"readonly", protectedFile}, {"stereo", stereo}, {"presets", presetsLoaded},
        {"service", serviceFields}, {"onair", namesOnAir},
        {"onecarrier", oneCarrierSends}};
    for (const auto& c : cases)
        if (only.empty() || only == c.first) c.second();

    QDir(root).removeRecursively();
    std::printf("\n%s (%d failures)\n", g_fail == 0 ? "ALL PASS" : "FAILURES", g_fail);
    return g_fail == 0 ? 0 : 1;
}
