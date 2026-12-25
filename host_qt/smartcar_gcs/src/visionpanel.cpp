#include "visionpanel.h"

#include <QComboBox>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QPixmap>
#include <QPushButton>
#include <QSlider>
#include <QVBoxLayout>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "visionprocessor.h"

VisionPanel::VisionPanel(QWidget *parent)
    : QWidget(parent)
{
    setObjectName(QStringLiteral("visionPanel"));
    auto *root = new QVBoxLayout(this);

    auto *controls = new QHBoxLayout;
    modeBox_ = new QComboBox;
    modeBox_->addItems({tr("Fixed"), tr("Otsu"), tr("Adaptive")});
    modeBox_->setCurrentIndex(1);

    stageBox_ = new QComboBox;
    stageBox_->addItems({tr("Overlay"), tr("Binary"), tr("Canny"), tr("Contours")});

    auto *synthBtn = new QPushButton(tr("Synthetic Frame"));
    auto *loadBtn = new QPushButton(tr("Load Image..."));

    controls->addWidget(new QLabel(tr("Mode:")));
    controls->addWidget(modeBox_);
    controls->addWidget(new QLabel(tr("Stage:")));
    controls->addWidget(stageBox_);
    controls->addWidget(synthBtn);
    controls->addWidget(loadBtn);
    controls->addStretch();
    root->addLayout(controls);

    auto *sliders = new QHBoxLayout;
    threshSlider_ = new QSlider(Qt::Horizontal);
    threshSlider_->setRange(20, 220);
    threshSlider_->setValue(85);
    cannyLowSlider_ = new QSlider(Qt::Horizontal);
    cannyLowSlider_->setRange(10, 150);
    cannyLowSlider_->setValue(50);
    cannyHighSlider_ = new QSlider(Qt::Horizontal);
    cannyHighSlider_->setRange(50, 250);
    cannyHighSlider_->setValue(150);

    sliders->addWidget(new QLabel(tr("Thresh:")));
    sliders->addWidget(threshSlider_);
    sliders->addWidget(new QLabel(tr("Canny L:")));
    sliders->addWidget(cannyLowSlider_);
    sliders->addWidget(new QLabel(tr("Canny H:")));
    sliders->addWidget(cannyHighSlider_);
    root->addLayout(sliders);

    imageLabel_ = new QLabel;
    imageLabel_->setAlignment(Qt::AlignCenter);
    imageLabel_->setMinimumSize(320, 240);
    imageLabel_->setStyleSheet(QStringLiteral("background:#0f172a; border-radius:6px;"));
    root->addWidget(imageLabel_, 1);

    metricsLabel_ = new QLabel;
    metricsLabel_->setStyleSheet(QStringLiteral("font-family: Consolas, monospace; font-size: 11px;"));
    root->addWidget(metricsLabel_);

    connect(synthBtn, &QPushButton::clicked, this, &VisionPanel::loadSynthetic);
    connect(loadBtn, &QPushButton::clicked, this, &VisionPanel::loadImageFile);
    connect(modeBox_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &VisionPanel::reprocess);
    connect(stageBox_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &VisionPanel::reprocess);
    connect(threshSlider_, &QSlider::valueChanged, this, &VisionPanel::reprocess);
    connect(cannyLowSlider_, &QSlider::valueChanged, this, &VisionPanel::reprocess);
    connect(cannyHighSlider_, &QSlider::valueChanged, this, &VisionPanel::reprocess);

    loadSynthetic();
}

void VisionPanel::loadSynthetic()
{
    currentBgr_ = VisionProcessor::generateSyntheticFrame(0.18, true);
    reprocess();
}

void VisionPanel::loadImageFile()
{
    const QString path = QFileDialog::getOpenFileName(
        this, tr("Open Road Image"), QString(), tr("Images (*.png *.jpg *.jpeg *.bmp)"));
    if (path.isEmpty())
        return;
    cv::Mat loaded = cv::imread(path.toStdString());
    if (!loaded.empty()) {
        currentBgr_ = loaded;
        reprocess();
    }
}

void VisionPanel::reprocess()
{
    if (currentBgr_.empty())
        return;
    VisionParams params;
    params.mode = static_cast<ThresholdMode>(modeBox_->currentIndex());
    params.fixedThreshold = threshSlider_->value();
    params.cannyLow = cannyLowSlider_->value();
    params.cannyHigh = std::max(params.cannyLow + 10, cannyHighSlider_->value());

    const VisionResult res = VisionProcessor::process(currentBgr_, params);
    cv::Mat shown;
    switch (stageBox_->currentIndex()) {
    case 1: shown = res.binary; break;
    case 2: shown = res.canny; break;
    case 3: shown = res.contours; break;
    default: shown = res.overlay; break;
    }

    const QImage img = matToQImage(shown);
    imageLabel_->setPixmap(QPixmap::fromImage(img).scaled(
        imageLabel_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    metricsLabel_->setText(
        tr("offset=%1 | conf=%2 | contours=%3 | canny_px=%4 | target=%5 (score=%6)")
            .arg(res.laneOffset, 0, 'f', 3)
            .arg(res.confidence, 0, 'f', 2)
            .arg(res.contourCount)
            .arg(res.cannyEdgePixels)
            .arg(res.targetFound ? tr("FOUND") : tr("no"))
            .arg(res.targetScore, 0, 'f', 3));
}

QImage VisionPanel::matToQImage(const cv::Mat &mat) const
{
    if (mat.type() == CV_8UC1) {
        return QImage(mat.data, mat.cols, mat.rows, static_cast<int>(mat.step),
                      QImage::Format_Grayscale8).copy();
    }
    cv::Mat rgb;
    cv::cvtColor(mat, rgb, cv::COLOR_BGR2RGB);
    return QImage(rgb.data, rgb.cols, rgb.rows, static_cast<int>(rgb.step),
                  QImage::Format_RGB888).copy();
}
