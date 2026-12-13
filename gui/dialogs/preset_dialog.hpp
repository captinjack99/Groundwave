/**
 * @file preset_dialog.hpp
 */
#pragma once
#include "../../include/app_state.hpp"
#include "../style.hpp"
#include <QDialog>
#include <QTableWidget>
#include <QLabel>
#include <QLineEdit>
#include <string>
#include <QSpinBox>

namespace gw {

class PresetDialog : public QDialog {
    Q_OBJECT
public:
    explicit PresetDialog(AppState& state, QWidget* parent = nullptr);

signals:
    void presetLoaded();

private slots:
    void onLoad();
    void onSave();
    void onRename();
    void onRowDoubleClicked(int row, int col);
    void onSelectionChanged();

private:
    void buildUi();
    void refreshTable();
    bool showRefusal(int row, const std::string& why);
    QString describePreset(const PresetConfig& p) const;

    AppState&     state_;
    QTableWidget* table_;
    QSpinBox*     slot_spin_;
    QLineEdit*    name_edit_;
    QLabel*       note_ = nullptr;
};

} // namespace gw
