#pragma once

#include <QWidget>
#include <opencv2/core.hpp>

class QComboBox;
class QLabel;
class QSlider;

// Interactive C++ OpenCV stage inspector (Overlay / Binary / Canny / Contours).
class VisionPanel : public QWidget {
    Q_OBJECT
public:
    explicit VisionPanel(QWidget *parent = nullptr);

private slots:
    void loadSynthetic();
    void loadImageFile();
    void reprocess();

private:
    QImage matToQImage(const cv::Mat &mat) const;

    cv::Mat currentBgr_;
    QComboBox *stageBox_ = nullptr;
    QComboBox *modeBox_ = nullptr;
    QSlider *threshSlider_ = nullptr;
    QSlider *cannyLowSlider_ = nullptr;
    QSlider *cannyHighSlider_ = nullptr;
    QLabel *imageLabel_ = nullptr;
    QLabel *metricsLabel_ = nullptr;
};
