#include "scenemapview.h"

#include <QGraphicsEllipseItem>
#include <QGraphicsRectItem>
#include <QGraphicsScene>
#include <QGraphicsSimpleTextItem>

namespace {
constexpr double kSceneW = 300;
constexpr double kSceneH = 340;
constexpr double kCarY = 290;          // car nose line
constexpr double kMaxRangeM = 2.0;     // distances beyond this pin to the top
constexpr double kPxPerMetre = 120.0;  // obstacle bar travel
}  // namespace

SceneMapView::SceneMapView(QWidget *parent)
    : QGraphicsView(parent)
{
    auto *scene = new QGraphicsScene(0, 0, kSceneW, kSceneH, this);
    setScene(scene);
    setRenderHint(QPainter::Antialiasing);
    setMinimumSize(300, 340);

    // Car body + nose
    scene->addRect(110, kCarY, 80, 44, QPen(Qt::darkGray), QBrush(QColor(70, 110, 180)));
    scene->addRect(128, kCarY - 14, 44, 14, QPen(Qt::darkGray), QBrush(QColor(70, 110, 180)));

    // IR lamps across the nose: bit3 leftmost .. bit0 rightmost
    for (int i = 0; i < 4; ++i) {
        irLamps_[i] = scene->addEllipse(112 + i * 20, kCarY - 30, 14, 14,
                                        QPen(Qt::darkGray), QBrush(Qt::lightGray));
    }
    auto *irLabel = scene->addSimpleText(tr("IR line sensors"));
    irLabel->setPos(104, kCarY + 48);

    // Obstacle bar (width = car width, height grows as the obstacle nears)
    obstacleBar_ = scene->addRect(110, kCarY - 40, 80, 8, QPen(Qt::darkRed),
                                  QBrush(QColor(210, 60, 60)));
    obstacleBar_->setVisible(false);
    distanceLabel_ = scene->addSimpleText(tr("no data"));
    distanceLabel_->setPos(118, 8);
}

void SceneMapView::setTelemetry(double distanceM, int irMask)
{
    for (int i = 0; i < 4; ++i) {
        const bool on = (irMask >> (3 - i)) & 1;
        irLamps_[i]->setBrush(on ? QBrush(QColor(240, 170, 0)) : QBrush(Qt::lightGray));
    }
    if (distanceM < 0.0) {
        obstacleBar_->setVisible(false);
        distanceLabel_->setText(tr("range invalid (no echo)"));
        return;
    }
    const double clamped = qBound(0.0, distanceM, kMaxRangeM);
    const double barY = (kCarY - 40) - clamped * kPxPerMetre;
    obstacleBar_->setRect(110, barY, 80, 8);
    obstacleBar_->setBrush(distanceM <= 0.18 ? QBrush(QColor(210, 40, 40))
                           : distanceM <= 0.40 ? QBrush(QColor(230, 160, 0))
                                               : QBrush(QColor(90, 170, 90)));
    obstacleBar_->setVisible(true);
    distanceLabel_->setText(tr("obstacle %1 m").arg(distanceM, 0, 'f', 2));
}
