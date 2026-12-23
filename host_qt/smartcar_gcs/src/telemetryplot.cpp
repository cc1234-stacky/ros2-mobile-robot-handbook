#include "telemetryplot.h"

#include <QPainter>
#include <QPainterPath>

TelemetryPlot::TelemetryPlot(QWidget *parent)
    : QWidget(parent)
{
    setMinimumSize(320, 160);
    setAutoFillBackground(true);
}

void TelemetryPlot::appendSample(double distanceM)
{
    samples_.push_back(distanceM);
    while (static_cast<int>(samples_.size()) > kMaxSamples)
        samples_.pop_front();
    update();
}

void TelemetryPlot::clear()
{
    samples_.clear();
    update();
}

void TelemetryPlot::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF plot = rect().adjusted(36, 10, -10, -22);
    p.fillRect(rect(), palette().base());
    p.setPen(palette().mid().color());
    p.drawRect(plot);

    auto yFor = [&](double metres) {
        const double clamped = qBound(0.0, metres, kMaxRangeM);
        return plot.bottom() - (clamped / kMaxRangeM) * plot.height();
    };

    // Firmware buzzer thresholds: 0.40 m chirp, 0.18 m emergency stop.
    p.setPen(QPen(QColor(230, 160, 0), 1, Qt::DashLine));
    p.drawLine(QPointF(plot.left(), yFor(0.40)), QPointF(plot.right(), yFor(0.40)));
    p.setPen(QPen(QColor(210, 40, 40), 1, Qt::DashLine));
    p.drawLine(QPointF(plot.left(), yFor(0.18)), QPointF(plot.right(), yFor(0.18)));

    p.setPen(palette().text().color());
    p.drawText(2, static_cast<int>(yFor(kMaxRangeM)) + 4, tr("2m"));
    p.drawText(2, static_cast<int>(yFor(0.0)) + 4, tr("0"));
    p.drawText(static_cast<int>(plot.left()), height() - 4,
               tr("ultrasonic distance, last 15 s (gaps = invalid / no echo)"));

    if (samples_.size() < 2)
        return;
    const double dx = plot.width() / (kMaxSamples - 1);
    const double x0 = plot.right() - dx * (static_cast<int>(samples_.size()) - 1);
    QPainterPath path;
    bool penDown = false;
    for (int i = 0; i < static_cast<int>(samples_.size()); ++i) {
        const double d = samples_[i];
        if (d < 0.0) {  // invalid reading: break the line, never fake it
            penDown = false;
            continue;
        }
        const QPointF pt(x0 + dx * i, yFor(d));
        if (!penDown) {
            path.moveTo(pt);
            penDown = true;
        } else {
            path.lineTo(pt);
        }
    }
    p.setPen(QPen(QColor(30, 120, 220), 2));
    p.drawPath(path);
}
