#pragma once

#include <QWidget>

#include <deque>

// QPainter scrolling plot of ultrasonic distance (m) over the last N
// seconds. Invalid readings (-1) break the line instead of being plotted
// as a fake clear path. Two threshold lines mirror the firmware buzzer:
// 0.40 m proximity chirp, 0.18 m emergency stop.
class TelemetryPlot : public QWidget {
    Q_OBJECT
public:
    explicit TelemetryPlot(QWidget *parent = nullptr);

    void appendSample(double distanceM);  // -1.0 = invalid
    void clear();

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    static constexpr int kMaxSamples = 20 * 15;  // 15 s at 20 Hz
    static constexpr double kMaxRangeM = 2.0;
    std::deque<double> samples_;
};
