/**
 * @file stereo_dialog.hpp
 * @brief Choice of stereo on two layers: Mid on the strong layer and Side on
 *        the weak one, one of the layered modes of the link mode table.
 */
#pragma once

#include "../../include/link_rate.hpp"
#include "../widgets/hier_flow_widget.hpp"

#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QLabel>
#include <QTreeWidget>

#include <array>
#include <cstdint>
#include <string>

namespace gw {

/** One layered mode as it would run on the carrier set now. */
struct StereoModeFigures {
    uint8_t     mode = 0;
    std::string refusal;            ///< why it cannot carry stereo here ("" = it can)
    double      mid_bps = 0.0;      ///< 0 when the carrier cannot run it at all
    double      side_bps = 0.0;
    float       mid_needs_db = 0.f;  ///< Es/N0 at 1 % codeword loss
    float       side_needs_db = 0.f;
};

/** Below this the Side is worth a note: stereo sounds narrow and rough. */
inline constexpr double kStereoGoodSideBps = 12000.0;

/** The figures of all layered modes, in table order, for carrier 1 of `in`
 *  (its own layered mode is not used). */
std::array<StereoModeFigures, kLinkModeLayeredCount> stereoModeFigures(const LinkRateInputs& in);

/** The mode to propose: of those that fit with a Side of kStereoGoodSideBps or
 *  more, the one a listener gets stereo from at the lowest signal; else the
 *  same of all that fit. 0 when none fits. */
uint8_t proposedStereoMode(const std::array<StereoModeFigures, kLinkModeLayeredCount>& figures);

class StereoDialog : public QDialog {
    Q_OBJECT
public:
    /** @param in  carrier 1 as set now, with its layered mode (0 = off). */
    explicit StereoDialog(const LinkRateInputs& in, QWidget* parent = nullptr);

    /** The carrier changed while the dialog is open: work the figures out
     *  again and keep the choice, unless another stereo mode was set (a preset
     *  or a file was loaded): that one is shown then. */
    void setCarrier(const LinkRateInputs& in);

    /** The chosen layered mode, or 0 for off. */
    uint8_t selectedMode() const;

private:
    void fill(uint8_t select);
    void refreshNotes();

    std::array<StereoModeFigures, kLinkModeLayeredCount> figures_{};
    uint8_t           set_mode_ = 0;      ///< the carrier's mode when last shown
    HierFlowWidget*   flow_   = nullptr;  ///< the chosen mode drawn
    QCheckBox*        enable_ = nullptr;
    QTreeWidget*      list_   = nullptr;
    QLabel*           none_   = nullptr;  ///< why no mode fits
    QLabel*           note_   = nullptr;  ///< a weak Side
    QDialogButtonBox* buttons_ = nullptr;
};

} // namespace gw
