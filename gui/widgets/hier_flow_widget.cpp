/**
 * @file hier_flow_widget.cpp
 */
#include "hier_flow_widget.hpp"
#include "../style.hpp"
#include "../../include/layer_cells.hpp"
#include "../../include/snr_calculator.hpp"   // fecRateName

#include <QPaintEvent>
#include <QPainter>

#include <algorithm>
#include <cmath>

namespace gw {

HierFlowWidget::HierFlowWidget(QWidget* parent) : QWidget(parent) {
    setMinimumSize(minimumSizeHint());
}

void HierFlowWidget::setLayers(uint8_t mode, double mid_bps, double side_bps) {
    mode_     = mode;
    mid_bps_  = mid_bps;
    side_bps_ = side_bps;
    update();
}

void HierFlowWidget::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), style::plotBg());

    const LinkMode* m = linkMode(mode_);
    const bool on = m && m->hierarchy != 0;
    const QColor dim = style::plotTextFaint();
    const QColor mid_color(48, 209, 88), side_color(255, 159, 10), accent(0, 153, 255);

    QFont font = p.font();
    font.setPixelSize(10);
    p.setFont(font);

    const auto box = [&](const QRectF& r, const QString& text, const QColor& color) {
        p.setPen(QPen(on ? color : dim, 1));
        p.setBrush(on ? QColor(color.red(), color.green(), color.blue(), 30) : style::plotRaised());
        p.drawRoundedRect(r, 4, 4);
        p.setPen(on ? style::plotText() : dim);
        p.drawText(r, Qt::AlignCenter, text);
    };
    const auto arrow = [&](double x1, double x2, double y) {
        p.setPen(QPen(on ? accent : dim, 1));
        p.drawLine(QPointF(x1, y), QPointF(x2, y));
        p.setBrush(on ? accent : dim);
        p.drawPolygon(QPolygonF{QPointF(x2, y), QPointF(x2 - 5, y - 3), QPointF(x2 - 5, y + 3)});
    };

    const double inset = std::min(height() - 8.0, 130.0);
    const double gap = 14.0;
    const double col = (width() - inset - 16.0 - 3.0 * gap) / 3.0;
    const double row = (height() - 24.0) / 2.0;
    const double x0 = 8.0, x1 = x0 + col + gap, x2 = x1 + col + gap;

    for (int i = 0; i < 2; ++i) {
        const double top = 8.0 + i * (row + 8.0), center = top + row / 2.0;
        const QColor c = i == 0 ? mid_color : side_color;
        box(QRectF(x0, top, col, row), i == 0 ? "Mid = (L + R) / 2" : "Side = (L − R) / 2", c);
        QString code = "Opus and LDPC";
        if (on) code = QString("Opus, LDPC %1").arg(fecRateName(linkMode(i == 0 ? m->hp_mode : m->lp_mode)->rate));
        const double bps = i == 0 ? mid_bps_ : side_bps_;
        if (on && bps > 0.0) code += QString("\n%1 kb/s").arg(bps / 1000.0, 0, 'f', 1);
        box(QRectF(x1, top, col, row), code, c);
        box(QRectF(x2, top, col, row), i == 0 ? "Strong layer\nweak signals keep it" : "Weak layer\nneeds a stronger signal", c);
        arrow(x0 + col, x1, center);
        arrow(x1 + col, x2, center);
    }

    // The points of the joined constellation.
    const QRectF plot(width() - inset - 4.0, 4.0, inset, inset);
    p.setPen(QPen(style::plotBorder(), 1));
    p.setBrush(style::plotWell());
    p.drawRoundedRect(plot, 6, 6);
    if (!on) {
        p.setPen(dim);
        p.drawText(plot, Qt::AlignCenter, "stereo off");
        return;
    }
    const ComplexBuf points = layerConstellation(m->hierarchy);
    float extent = 0.f;
    for (const auto& s : points) extent = std::max({extent, std::abs(s.real()), std::abs(s.imag())});
    if (extent <= 0.f) return;
    const double scale = (inset / 2.0 - 10.0) / extent;
    const QPointF c = plot.center();
    p.setPen(QPen(style::plotGrid(), 0.5));
    p.drawLine(QPointF(plot.left(), c.y()), QPointF(plot.right(), c.y()));
    p.drawLine(QPointF(c.x(), plot.top()), QPointF(c.x(), plot.bottom()));
    p.setPen(Qt::NoPen);
    p.setBrush(accent);
    for (const auto& s : points)
        p.drawEllipse(QPointF(c.x() + s.real() * scale, c.y() - s.imag() * scale), 2.2, 2.2);
}

} // namespace gw
