#include "scenemapview.h"

#include <QFont>
#include <QGraphicsEllipseItem>
#include <QGraphicsLineItem>
#include <QGraphicsRectItem>
#include <QGraphicsScene>
#include <QGraphicsSimpleTextItem>
#include <QResizeEvent>

namespace {
constexpr double kSceneW = 320.0;
constexpr double kSceneH = 380.0;
constexpr double kHeaderY = 10.0;
constexpr double kObstacleZeroY = 268.0;  // bar y at 0.0 m (top = 48.0 at 2.0 m)
constexpr double kObstacleBarH = 8.0;
constexpr double kCarY = 312.0;           // car body top
constexpr double kMaxRangeM = 2.0;        // distances beyond this pin to the top
constexpr double kPxPerMetre = 110.0;     // 2.0 m -> y = 48.0, clear below header
}  // namespace

SceneMapView::SceneMapView(QWidget *parent)
    : QGraphicsView(parent)
{
    auto *scene = new QGraphicsScene(0, 0, kSceneW, kSceneH, this);
    scene->setBackgroundBrush(QColor(248, 250, 252));
    setScene(scene);
    setRenderHint(QPainter::Antialiasing);
    setMinimumSize(320, 360);
    setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

    // Subtle distance reference guides in the ultrasonic corridor
    const QFont tickFont(QStringLiteral("Sans"), 8);
    const struct {
        double metres;
        QColor color;
        Qt::PenStyle style;
    } guides[] = {
        {2.00, QColor(203, 213, 225), Qt::DotLine},
        {1.00, QColor(203, 213, 225), Qt::DotLine},
        {0.40, QColor(217, 119, 6), Qt::DashLine},
        {0.18, QColor(220, 38, 38), Qt::DashLine},
    };
    for (const auto &g : guides) {
        const double gy = kObstacleZeroY - g.metres * kPxPerMetre;
        scene->addLine(24.0, gy, kSceneW - 52.0, gy, QPen(g.color, 1, g.style));
        auto *tick = scene->addSimpleText(QStringLiteral("%1m").arg(g.metres, 0, 'f', 2), tickFont);
        tick->setBrush(g.color.darker(120));
        tick->setPos(kSceneW - 48.0, gy - tick->boundingRect().height() / 2.0);
    }

    // Car wheels + body + nose
    const QPen carPen(QColor(30, 58, 138), 1.2);
    const QBrush carBrush(QColor(59, 130, 246));
    const QBrush wheelBrush(QColor(51, 65, 85));
    scene->addRect(108.0, kCarY + 6.0, 10.0, 28.0, QPen(Qt::NoPen), wheelBrush);
    scene->addRect(202.0, kCarY + 6.0, 10.0, 28.0, QPen(Qt::NoPen), wheelBrush);
    scene->addRect(120.0, kCarY, 80.0, 40.0, carPen, carBrush);
    scene->addRect(138.0, kCarY - 12.0, 44.0, 12.0, carPen, QBrush(QColor(37, 99, 235)));

    // IR lamps across the nose: bit3 leftmost .. bit0 rightmost
    for (int i = 0; i < 4; ++i) {
        irLamps_[i] = scene->addEllipse(122.0 + i * 20.0, kCarY - 28.0, 14.0, 14.0,
                                        QPen(QColor(100, 116, 139)),
                                        QBrush(QColor(226, 232, 240)));
    }
    irLabel_ = scene->addSimpleText(tr("IR line sensors"));
    irLabel_->setBrush(QColor(71, 85, 105));
    centerTextItem(irLabel_, kCarY + 44.0);

    // Obstacle bar (width = car width, travels strictly below distanceLabel_)
    obstacleBar_ = scene->addRect(120.0, kObstacleZeroY, 80.0, kObstacleBarH,
                                  QPen(QColor(153, 27, 27)),
                                  QBrush(QColor(220, 38, 38)));
    obstacleBar_->setVisible(false);

    QFont headerFont;
    headerFont.setBold(true);
    distanceLabel_ = scene->addSimpleText(tr("no data"), headerFont);
    distanceLabel_->setBrush(QColor(30, 41, 59));
    centerTextItem(distanceLabel_, kHeaderY);
}

void SceneMapView::centerTextItem(QGraphicsSimpleTextItem *item, double y)
{
    if (!item)
        return;
    const QRectF br = item->boundingRect();
    const double x = qBound(4.0, (kSceneW - br.width()) / 2.0, kSceneW - br.width() - 4.0);
    item->setPos(x, y);
}

void SceneMapView::resizeEvent(QResizeEvent *event)
{
    QGraphicsView::resizeEvent(event);
    fitInView(sceneRect(), Qt::KeepAspectRatio);
}

void SceneMapView::setTelemetry(double distanceM, int irMask)
{
    for (int i = 0; i < 4; ++i) {
        const bool on = (irMask >> (3 - i)) & 1;
        irLamps_[i]->setBrush(on ? QBrush(QColor(245, 158, 11))
                                 : QBrush(QColor(226, 232, 240)));
        irLamps_[i]->setPen(on ? QPen(QColor(180, 83, 9), 1.5)
                               : QPen(QColor(100, 116, 139), 1.0));
    }
    if (distanceM < 0.0) {
        obstacleBar_->setVisible(false);
        distanceLabel_->setText(tr("range invalid (no echo)"));
        distanceLabel_->setBrush(QColor(180, 83, 9));
        centerTextItem(distanceLabel_, kHeaderY);
        return;
    }
    const double clamped = qBound(0.0, distanceM, kMaxRangeM);
    const double barY = kObstacleZeroY - clamped * kPxPerMetre;
    obstacleBar_->setRect(120.0, barY, 80.0, kObstacleBarH);
    const QColor fill = distanceM <= 0.18 ? QColor(220, 38, 38)
                        : distanceM <= 0.40 ? QColor(217, 119, 6)
                                            : QColor(22, 163, 74);
    obstacleBar_->setBrush(fill);
    obstacleBar_->setPen(QPen(fill.darker(130)));
    obstacleBar_->setVisible(true);
    distanceLabel_->setText(tr("obstacle %1 m").arg(distanceM, 0, 'f', 2));
    distanceLabel_->setBrush(QColor(30, 41, 59));
    centerTextItem(distanceLabel_, kHeaderY);
}
