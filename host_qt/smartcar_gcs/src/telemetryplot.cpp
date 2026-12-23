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
    p.fillRect(rect(), QColor(255, 255, 255));

    const QRectF plot = rect().adjusted(44, 12, -52, -24);
    p.fillRect(plot, QColor(248, 250, 252));
    p.setPen(QColor(203, 213, 225));
    p.drawRect(plot);

    auto yFor = [&](double metres) {
        const double clamped = qBound(0.0, metres, kMaxRangeM);
        return plot.bottom() - (clamped / kMaxRangeM) * plot.height();
    };

    // Subtle horizontal gridlines
    QFont labelFont = p.font();
    labelFont.setPointSize(8);
    p.setFont(labelFont);
    for (double m : {0.5, 1.0, 1.5}) {
        const double y = yFor(m);
        p.setPen(QPen(QColor(226, 232, 240), 1, Qt::DotLine));
        p.drawLine(QPointF(plot.left() + 1, y), QPointF(plot.right() - 1, y));
    }

    // Firmware buzzer thresholds: 0.40 m chirp, 0.18 m emergency stop.
    const double yWarn = yFor(0.40);
    const double yStop = yFor(0.18);
    p.setPen(QPen(QColor(217, 119, 6), 1, Qt::DashLine));
    p.drawLine(QPointF(plot.left(), yWarn), QPointF(plot.right(), yWarn));
    p.drawText(QRectF(plot.right() + 4, yWarn - 7, 46, 14), Qt::AlignVCenter, tr("0.40m"));

    p.setPen(QPen(QColor(220, 38, 38), 1, Qt::DashLine));
    p.drawLine(QPointF(plot.left(), yStop), QPointF(plot.right(), yStop));
    p.drawText(QRectF(plot.right() + 4, yStop - 7, 46, 14), Qt::AlignVCenter, tr("0.18m"));

    p.setPen(QColor(71, 85, 105));
    p.drawText(QRectF(4, yFor(kMaxRangeM) - 7, 36, 14), Qt::AlignRight | Qt::AlignVCenter, tr("2.0m"));
    p.drawText(QRectF(4, yFor(1.0) - 7, 36, 14), Qt::AlignRight | Qt::AlignVCenter, tr("1.0m"));
    p.drawText(QRectF(4, yFor(0.0) - 7, 36, 14), Qt::AlignRight | Qt::AlignVCenter, tr("0.0m"));
    p.drawText(QRectF(plot.left(), height() - 19, plot.width(), 16),
               Qt::AlignLeft | Qt::AlignVCenter,
               tr("Ultrasonic distance, last 15 s (gaps = invalid / no echo)"));

    if (samples_.size() < 2)
        return;
    const double dx = plot.width() / (kMaxSamples - 1);
    const double x0 = plot.right() - dx * (static_cast<int>(samples_.size()) - 1);
    QPainterPath strokePath;
    QPainterPath fillPath;
    bool penDown = false;
    QPointF segStart;
    QPointF prevPt;
    auto closeFillSegment = [&] {
        if (penDown) {
            fillPath.lineTo(prevPt.x(), plot.bottom());
            fillPath.lineTo(segStart.x(), plot.bottom());
            fillPath.closeSubpath();
        }
    };
    for (int i = 0; i < static_cast<int>(samples_.size()); ++i) {
        const double d = samples_[i];
        if (d < 0.0) {  // invalid reading: break the line, never fake it
            closeFillSegment();
            penDown = false;
            continue;
        }
        const QPointF pt(x0 + dx * i, yFor(d));
        if (!penDown) {
            strokePath.moveTo(pt);
            fillPath.moveTo(pt);
            segStart = pt;
            penDown = true;
        } else {
            strokePath.lineTo(pt);
            fillPath.lineTo(pt);
        }
        prevPt = pt;
    }
    closeFillSegment();

    p.fillPath(fillPath, QColor(37, 99, 235, 28));
    p.setPen(QPen(QColor(37, 99, 235), 2));
    p.drawPath(strokePath);
}
