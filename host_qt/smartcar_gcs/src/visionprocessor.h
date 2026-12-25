#pragma once

#include <opencv2/core.hpp>
#include <string>

enum class ThresholdMode {
    Fixed = 0,
    Otsu = 1,
    Adaptive = 2,
};

struct VisionParams {
    ThresholdMode mode = ThresholdMode::Otsu;
    int fixedThreshold = 85;
    int cannyLow = 50;
    int cannyHigh = 150;
    double roiTopRatio = 0.55;
    double templateThreshold = 0.80;
};

struct VisionResult {
    double laneOffset = 0.0;      // normalized [-1, +1]
    double confidence = 0.0;      // [0, 1]
    int cannyEdgePixels = 0;
    int contourCount = 0;
    bool targetFound = false;
    double targetScore = 0.0;
    cv::Rect targetRect;

    cv::Mat overlay;
    cv::Mat binary;
    cv::Mat canny;
    cv::Mat contours;
};

class VisionProcessor {
public:
    static cv::Mat generateSyntheticFrame(double laneOffsetNorm, bool drawRedTarget);
    static cv::Mat makeRedTargetTemplate();
    static VisionResult process(const cv::Mat &bgr, const VisionParams &params = VisionParams());
};
