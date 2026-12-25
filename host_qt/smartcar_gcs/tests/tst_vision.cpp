#include <QtTest>

#include "visionprocessor.h"

class TestVision : public QObject {
    Q_OBJECT

private slots:
    void centeredLaneHasNearZeroOffset()
    {
        const cv::Mat frame = VisionProcessor::generateSyntheticFrame(0.0, false);
        VisionParams p;
        p.mode = ThresholdMode::Otsu;
        const VisionResult res = VisionProcessor::process(frame, p);
        QVERIFY(qAbs(res.laneOffset) < 0.08);
        QVERIFY(res.confidence > 0.4);
        QVERIFY(res.cannyEdgePixels > 50);
        QVERIFY(res.contourCount >= 1);
        QVERIFY(!res.targetFound);
        QVERIFY(res.targetScore < 0.70);
    }

    void leftAndRightOffsetSignsMatch()
    {
        const cv::Mat leftFrame = VisionProcessor::generateSyntheticFrame(-0.5, false);
        const cv::Mat rightFrame = VisionProcessor::generateSyntheticFrame(0.5, false);
        const VisionResult l = VisionProcessor::process(leftFrame);
        const VisionResult r = VisionProcessor::process(rightFrame);
        QVERIFY(l.laneOffset < -0.15);
        QVERIFY(r.laneOffset > 0.15);
    }

    void allThresholdModesProduceValidMask()
    {
        const cv::Mat frame = VisionProcessor::generateSyntheticFrame(0.2, false);
        for (ThresholdMode mode : {ThresholdMode::Fixed, ThresholdMode::Otsu, ThresholdMode::Adaptive}) {
            VisionParams p;
            p.mode = mode;
            const VisionResult res = VisionProcessor::process(frame, p);
            QVERIFY(!res.binary.empty());
            QVERIFY(cv::countNonZero(res.binary) > 100);
        }
    }

    void templateMatchDetectsRedTarget()
    {
        const cv::Mat frame = VisionProcessor::generateSyntheticFrame(0.0, true);
        const VisionResult res = VisionProcessor::process(frame);
        QVERIFY(res.targetFound);
        QVERIFY(res.targetScore >= 0.80);
        QVERIFY(res.targetRect.width >= 20 && res.targetRect.height >= 20);
    }
};

QTEST_MAIN(TestVision)
#include "tst_vision.moc"
