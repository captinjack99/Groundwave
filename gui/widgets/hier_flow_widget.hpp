/**
 * @file hier_flow_widget.hpp
 * @brief Signal-flow diagram of stereo on two layers, with the 16 points of
 *        the chosen layered mode.
 */
#pragma once

#include "../../include/link_modes.hpp"

#include <QWidget>

#include <cstdint>

namespace gw {

class HierFlowWidget : public QWidget {
    Q_OBJECT
public:
    explicit HierFlowWidget(QWidget* parent = nullptr);

    /** Show layered mode `mode` with the two layers' net rates in bit/s
     *  (0 = not known). Mode 0, or one that is not layered, draws the flow
     *  greyed out, as for stereo off. */
    void setLayers(uint8_t mode, double mid_bps, double side_bps);

    QSize sizeHint() const override { return QSize(580, 150); }
    QSize minimumSizeHint() const override { return QSize(480, 140); }

protected:
    void paintEvent(QPaintEvent* e) override;

private:
    uint8_t mode_     = 0;
    double  mid_bps_  = 0.0;
    double  side_bps_ = 0.0;
};

} // namespace gw
