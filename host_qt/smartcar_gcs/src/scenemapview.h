#pragma once

#include <QGraphicsView>

class QGraphicsEllipseItem;
class QGraphicsRectItem;
class QGraphicsSimpleTextItem;

// QGraphicsView 2D scene: car at the bottom, an obstacle bar whose height
// follows the ultrasonic distance, and the 4 IR line-sensor lamps across
// the car's nose (bit3 = leftmost, matching the $SENS mask order).
class SceneMapView : public QGraphicsView {
    Q_OBJECT
public:
    explicit SceneMapView(QWidget *parent = nullptr);

    void setTelemetry(double distanceM, int irMask);  // distanceM -1 = invalid

protected:
    void resizeEvent(QResizeEvent *event) override;

private:
    void centerTextItem(QGraphicsSimpleTextItem *item, double y);

    QGraphicsRectItem *obstacleBar_ = nullptr;
    QGraphicsSimpleTextItem *distanceLabel_ = nullptr;
    QGraphicsSimpleTextItem *irLabel_ = nullptr;
    QGraphicsEllipseItem *irLamps_[4] = {};
};
