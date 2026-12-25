#include "visionprocessor.h"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <vector>

cv::Mat VisionProcessor::makeRedTargetTemplate()
{
    cv::Mat tmpl(28, 28, CV_8UC3, cv::Scalar(40, 40, 220));
    cv::rectangle(tmpl, cv::Rect(2, 2, 24, 24), cv::Scalar(255, 255, 255), 2);
    return tmpl;
}

cv::Mat VisionProcessor::generateSyntheticFrame(double laneOffsetNorm, bool drawRedTarget)
{
    const int w = 320;
    const int h = 240;
    cv::Mat frame(h, w, CV_8UC3, cv::Scalar(210, 212, 215));

    // Horizon band
    cv::rectangle(frame, cv::Rect(0, 0, w, int(h * 0.45)), cv::Scalar(160, 175, 190), cv::FILLED);

    // Perspective dark lane line inside the bottom ROI
    const double clamped = std::max(-0.8, std::min(0.8, laneOffsetNorm));
    const int bottomCx = int(w * 0.5 + clamped * (w * 0.35));
    const int topCx = int(w * 0.5 + clamped * (w * 0.12));
    const int yTop = int(h * 0.52);

    std::vector<cv::Point> lanePoly = {
        {topCx - 10, yTop},
        {topCx + 10, yTop},
        {bottomCx + 24, h - 1},
        {bottomCx - 24, h - 1},
    };
    cv::fillConvexPoly(frame, lanePoly, cv::Scalar(24, 26, 28));

    if (drawRedTarget) {
        const cv::Mat tmpl = makeRedTargetTemplate();
        tmpl.copyTo(frame(cv::Rect(218, 128, tmpl.cols, tmpl.rows)));
    }
    return frame;
}

VisionResult VisionProcessor::process(const cv::Mat &bgr, const VisionParams &params)
{
    VisionResult res;
    if (bgr.empty())
        return res;

    const int w = bgr.cols;
    const int h = bgr.rows;
    const int roiY0 = std::max(0, std::min(h - 10, int(h * params.roiTopRatio)));

    // Trapezoidal ROI mask
    cv::Mat roiMask = cv::Mat::zeros(h, w, CV_8UC1);
    std::vector<cv::Point> roiPoly = {
        {int(w * 0.25), roiY0},
        {int(w * 0.75), roiY0},
        {w - 1, h - 1},
        {0, h - 1},
    };
    cv::fillConvexPoly(roiMask, roiPoly, cv::Scalar(255));

    cv::Mat gray, blurred;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray, blurred, cv::Size(5, 5), 0);

    cv::Mat rawBin;
    switch (params.mode) {
    case ThresholdMode::Fixed:
        cv::threshold(blurred, rawBin, params.fixedThreshold, 255, cv::THRESH_BINARY_INV);
        break;
    case ThresholdMode::Otsu: {
        // Compute Otsu inside ROI band only for realistic thresholding.
        cv::Mat band = blurred(cv::Rect(0, roiY0, w, h - roiY0));
        cv::Mat bandBin;
        cv::threshold(band, bandBin, 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
        rawBin = cv::Mat::zeros(h, w, CV_8UC1);
        bandBin.copyTo(rawBin(cv::Rect(0, roiY0, w, h - roiY0)));
        break;
    }
    case ThresholdMode::Adaptive:
        cv::adaptiveThreshold(blurred, rawBin, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C,
                              cv::THRESH_BINARY_INV, 15, 7);
        break;
    }

    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(rawBin, rawBin, cv::MORPH_OPEN, kernel);
    cv::bitwise_and(rawBin, roiMask, res.binary);

    // Canny edges inside ROI
    cv::Mat edges;
    cv::Canny(blurred, edges, params.cannyLow, params.cannyHigh);
    cv::bitwise_and(edges, roiMask, res.canny);
    res.cannyEdgePixels = cv::countNonZero(res.canny);

    // Contours & largest valid lane blob centroid
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(res.binary.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    res.contourCount = static_cast<int>(contours.size());
    res.contours = cv::Mat::zeros(h, w, CV_8UC3);
    cv::drawContours(res.contours, contours, -1, cv::Scalar(80, 220, 120), 2);

    res.overlay = bgr.clone();
    cv::polylines(res.overlay, roiPoly, true, cv::Scalar(255, 190, 40), 2);

    double bestArea = 0.0;
    int bestIdx = -1;
    const double minArea = double(w * (h - roiY0)) * 0.01;
    for (int i = 0; i < int(contours.size()); ++i) {
        const double area = cv::contourArea(contours[i]);
        if (area >= minArea && area > bestArea) {
            bestArea = area;
            bestIdx = i;
        }
    }

    if (bestIdx >= 0) {
        const cv::Moments m = cv::moments(contours[bestIdx]);
        if (m.m00 > 1e-6) {
            const double cx = m.m10 / m.m00;
            const double cy = m.m01 / m.m00;
            res.laneOffset = std::max(-1.0, std::min(1.0, (cx - w * 0.5) / (w * 0.5)));
            res.confidence = std::max(0.0, std::min(1.0, bestArea / (double(w * (h - roiY0)) * 0.10)));
            cv::circle(res.overlay, cv::Point(int(cx), int(cy)), 6, cv::Scalar(0, 255, 255), cv::FILLED);
            cv::line(res.overlay, cv::Point(w / 2, h - 1), cv::Point(int(cx), int(cy)),
                     cv::Scalar(0, 200, 255), 2);
        }
    }

    // Template matching for red stop marker
    const cv::Mat tmpl = makeRedTargetTemplate();
    if (bgr.cols >= tmpl.cols && bgr.rows >= tmpl.rows) {
        cv::Mat matchOut;
        cv::matchTemplate(bgr, tmpl, matchOut, cv::TM_CCOEFF_NORMED);
        double minVal = 0.0, maxVal = 0.0;
        cv::Point minLoc, maxLoc;
        cv::minMaxLoc(matchOut, &minVal, &maxVal, &minLoc, &maxLoc);
        res.targetScore = maxVal;
        if (maxVal >= params.templateThreshold) {
            res.targetFound = true;
            res.targetRect = cv::Rect(maxLoc.x, maxLoc.y, tmpl.cols, tmpl.rows);
            cv::rectangle(res.overlay, res.targetRect, cv::Scalar(0, 0, 255), 2);
        }
    }

    return res;
}
