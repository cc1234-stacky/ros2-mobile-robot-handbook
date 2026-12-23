#!/usr/bin/env python3
"""OpenCV lane / red-marker pipeline (pure cv2 + numpy, no ROS 2).

Extracted from the live path of vision_lane_detector.py and extended with
the stages the original inline code lacked: trapezoidal ROI mask, Otsu /
adaptive threshold comparison, Canny edges, contour filtering with
row-centre line fitting, HSV red-marker detection with contour
area/aspect filtering, and multi-scale template matching as a fallback.

The zero-dependency path (VisionLaneProcessor + --self-test in
vision_lane_detector.py) is untouched; this module is only imported by
the live ROS 2 node, the pytest suite and tools/vision_eval.py.

Pipeline (BGR frame in):
    trapezoid ROI (bottom 40%, near-wide/far-narrow)
      -> gray -> 5x5 Gaussian
      -> inverted threshold (fixed / Otsu / adaptive, selectable)
      -> morphological open
      -> findContours -> area/aspect/position filter -> row-centre fit
      -> centre-line x at the bottom row -> normalized offset [-1, 1]
    Canny edges are computed alongside for diagnostics / stage images.
    Red marker: HSV dual-range inRange -> contours -> area/aspect filter;
    if that fails and a template is supplied, matchTemplate fallback.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np


@dataclass
class CvPipelineParams:
    roi_top_ratio: float = 0.60        # ROI = bottom 40% of the frame
    roi_top_half_width: float = 0.22   # trapezoid top half-width (fraction of W)
    dark_luma_threshold: int = 85      # fixed-threshold mode
    threshold_mode: str = "fixed"      # "fixed" | "otsu" | "adaptive"
    min_lane_coverage: float = 0.03
    max_lane_coverage: float = 0.45
    min_contour_area_ratio: float = 0.01   # of ROI area
    # Lane contours are elongated: reject near-square blobs (shadow patch /
    # floor marking, long/short ~1) below min_contour_aspect and 1px-wide
    # scratches above max_contour_aspect. Keep the band wide (review
    # P1-1/P1-2): a perspective trapezoid lane (near-wide/far-narrow)
    # measures ~1.6-1.8, an L-bend ~1.2-1.8, a short/wide dash segment
    # ~1.3, and a thin diagonal lane up to ~34, while a square shadow
    # block is 1.0. Below the lower bound a contour can still be rescued
    # if it is clearly non-rectangular (solidity = contour area /
    # minAreaRect area below max_rescue_solidity: L-bends and wide
    # trapezoids ~0.5-0.7, a filled square/rectangle ~1.0) and touches
    # the bottom row, i.e. the lane entering from the bumper.
    min_contour_aspect: float = 1.25       # minAreaRect long/short side
    max_contour_aspect: float = 40.0       # minAreaRect long/short side
    max_rescue_solidity: float = 0.85
    canny_low: int = 50
    canny_high: int = 150                  # 3:1 hysteresis ratio
    red_min_area_ratio: float = 0.005
    red_max_aspect: float = 3.0
    template_threshold: float = 0.80       # TM_CCOEFF_NORMED peak
    template_scales: tuple = (0.8, 1.0, 1.2)
    template_min_std: float = 5.0          # gray-level std; below = degenerate


@dataclass
class CvPipelineResult:
    lane_offset: float            # [-1, 1]; negative = lane on the left
    confidence: float             # [0, 1]; < 0.60 triggers IR fallback
    target_detected: bool
    target_box: Optional[tuple] = None   # (x, y, w, h) in full-frame coords
    target_source: str = ""              # "hsv" | "template" | ""
    coverage: float = 0.0
    # Stage images for diagnostics / eval montages (ROI-sized unless noted)
    stages: dict = field(default_factory=dict)


def trapezoid_roi_mask(width: int, height: int, params: CvPipelineParams) -> np.ndarray:
    """Bottom-trapezoid mask: wide at the bumper, narrow at the horizon.

    Matches the ground-plane perspective (near field spans the full frame
    width, far field only the centre), so walls/shadows at the top corners
    never enter the lane statistics.
    """
    roi_y0 = int(height * params.roi_top_ratio)
    top_half = params.roi_top_half_width * width
    cx = width / 2.0
    pts = np.array(
        [
            [cx - top_half, roi_y0],
            [cx + top_half, roi_y0],
            [width - 1, height - 1],
            [0, height - 1],
        ],
        dtype=np.int32,
    )
    mask = np.zeros((height, width), dtype=np.uint8)
    cv2.fillPoly(mask, [pts], 255)
    return mask


def threshold_dark(gray: np.ndarray, params: CvPipelineParams) -> np.ndarray:
    """Inverted binarisation: dark lane pixels become 255.

    fixed:    known-good floor/line contrast, cheapest, breaks under
              uneven lighting.
    otsu:     adapts to global brightness, needs a bimodal histogram.
    adaptive: local mean threshold, survives gradients/shadow edges but
              can hallucinate texture on plain floor.
    """
    if params.threshold_mode == "otsu":
        _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    elif params.threshold_mode == "adaptive":
        mask = cv2.adaptiveThreshold(
            gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, 51, 10
        )
    else:
        _, mask = cv2.threshold(
            gray, params.dark_luma_threshold, 255, cv2.THRESH_BINARY_INV
        )
    return mask


def _filter_lane_contours(mask: np.ndarray, params: CvPipelineParams,
                          roi_area: float = 0.0) -> list:
    """Contours that could plausibly be the lane: enough area, not a
    near-square blob (shadow patch / floor marking) — the lane is long.

    roi_area is the trapezoid ROI's pixel count (min_contour_area_ratio is
    a fraction of the ROI, not of the whole frame; using the frame area
    rejected a lane clipped by the trapezoid edge at extreme offsets).
    """
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if roi_area <= 0:
        roi_area = float(mask.size)
    kept = []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < params.min_contour_area_ratio * roi_area:
            continue
        (_, _), (w, h), _ = cv2.minAreaRect(cnt)
        short, long_ = min(w, h), max(w, h)
        if short < 1.0:
            continue
        aspect = long_ / short
        # Two-sided band: a near-square shadow block (aspect ~1) must not
        # win contours[0] over the lane and drag the offset to +-1, and an
        # over-elongated scratch is not a lane either. (The previous nested
        # condition only rejected aspect < 1.2 when aspect > 24, i.e. never;
        # the 1.8-20 band that replaced it rejected perspective trapezoid
        # lanes, L-bends and thin diagonals -- review P1-1/P1-2.)
        if aspect > params.max_contour_aspect:
            continue
        if aspect < params.min_contour_aspect:
            # Rescue a wide trapezoid / L-bend: non-rectangular (low
            # solidity vs its minAreaRect, unlike a filled square shadow)
            # and reaching the bottom row like a lane at the bumper.
            solidity = area / (w * h) if w * h > 0 else 1.0
            touches_bottom = int(cnt[:, 0, 1].max()) >= mask.shape[0] - 2
            if solidity > params.max_rescue_solidity or not touches_bottom:
                continue
        kept.append(cnt)
    kept.sort(key=cv2.contourArea, reverse=True)
    return kept


def _fit_centreline_x(contours: list, bottom_y: int,
                      shape: tuple) -> Optional[float]:
    """Row-centre line fit over the kept lane contour(s) -> x at bottom row.

    Per-row mean x of the filled lane mask, then a least-squares line
    through the row centres. This replaces fitLine on contour points
    (review P3-1/P1-3): DIST_HUBER latches onto one slanted edge of a
    symmetric perspective trapezoid (offset bias ~0.15) and onto one of
    the twin edge strips adaptive thresholding makes of a wide lane,
    while DIST_L2 over an L-bend's outline extrapolates to the wrong
    side. Row centres are centred for trapezoid/twin-strip shapes,
    exact for a diagonal, and near-neutral for an L-bend.
    """
    mask = np.zeros(shape, np.uint8)
    cv2.drawContours(mask, contours, -1, 255, cv2.FILLED)
    rows_y, rows_x = [], []
    for y in range(shape[0]):
        xs = np.nonzero(mask[y])[0]
        if len(xs) >= 3:
            rows_y.append(y)
            rows_x.append(float(xs.mean()))
    if len(rows_y) < 5:
        return None
    ys = np.asarray(rows_y, float)
    xs = np.asarray(rows_x, float)
    if ys.max() - ys.min() < 30:
        # Short dash segment: extrapolating a slope to the bottom row is
        # noise; report its mean centre instead.
        return float(xs.mean())
    slope, intercept = np.polyfit(ys, xs, 1)
    return float(slope * bottom_y + intercept)


def detect_red_marker_hsv(bgr_roi: np.ndarray, params: CvPipelineParams):
    """HSV dual-range red (hue wraps at 0/180) + contour area/aspect filter.

    Returns (box_in_roi_coords or None, red_mask). The contour filter is
    what the original red-pixel-ratio check lacked: a red-ish shadow or a
    few hot pixels no longer count as a marker.
    """
    hsv = cv2.cvtColor(bgr_roi, cv2.COLOR_BGR2HSV)
    red1 = cv2.inRange(hsv, np.array([0, 110, 90]), np.array([10, 255, 255]))
    red2 = cv2.inRange(hsv, np.array([170, 110, 90]), np.array([180, 255, 255]))
    red_mask = cv2.bitwise_or(red1, red2)
    red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))

    contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    roi_area = float(red_mask.size)
    best = None
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < params.red_min_area_ratio * roi_area:
            continue
        x, y, w, h = cv2.boundingRect(cnt)
        aspect = max(w, h) / max(1, min(w, h))
        if aspect > params.red_max_aspect:
            continue
        if best is None or area > best[0]:
            best = (area, (x, y, w, h))
    return (best[1] if best else None), red_mask


def detect_template(bgr_roi: np.ndarray, template_bgr: np.ndarray,
                    params: CvPipelineParams):
    """Multi-scale TM_CCOEFF_NORMED fallback for the red marker.

    Only a fallback: normalised cross-correlation does not tolerate
    rotation or large scale change, which the HSV+contour path handles.
    Returns (box, peak_score) or (None, best_score_seen).
    """
    gray = cv2.cvtColor(bgr_roi, cv2.COLOR_BGR2GRAY)
    tpl_gray = cv2.cvtColor(template_bgr, cv2.COLOR_BGR2GRAY)
    # TM_CCOEFF_NORMED divides by the template's std-dev; a zero/near-zero
    # variance template (e.g. a solid-red sign crop) degenerates to a
    # perfect 1.0 score on any flat region. Reject it outright instead of
    # reporting a full-frame false positive.
    if float(tpl_gray.std()) < params.template_min_std:
        return None, -1.0
    best_box, best_score = None, -1.0
    for scale in params.template_scales:
        tw = int(tpl_gray.shape[1] * scale)
        th = int(tpl_gray.shape[0] * scale)
        if tw < 4 or th < 4 or tw > gray.shape[1] or th > gray.shape[0]:
            continue
        tpl = cv2.resize(tpl_gray, (tw, th), interpolation=cv2.INTER_AREA)
        res = cv2.matchTemplate(gray, tpl, cv2.TM_CCOEFF_NORMED)
        _, peak, _, peak_loc = cv2.minMaxLoc(res)
        if peak > best_score:
            best_score = float(peak)
            best_box = (peak_loc[0], peak_loc[1], tw, th)
    if best_score >= params.template_threshold:
        return best_box, best_score
    return None, best_score


def process_bgr_frame(
    bgr: np.ndarray,
    params: Optional[CvPipelineParams] = None,
    template_bgr: Optional[np.ndarray] = None,
    keep_stages: bool = False,
) -> CvPipelineResult:
    """Run the full pipeline on one BGR frame."""
    p = params or CvPipelineParams()
    if bgr is None or bgr.size == 0:
        return CvPipelineResult(0.0, 0.0, False)
    h, w = bgr.shape[:2]
    roi_y0 = int(h * p.roi_top_ratio)

    roi_mask = trapezoid_roi_mask(w, h, p)
    gray_full = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray_full, (5, 5), 0)
    dark = threshold_dark(gray, p)
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    dark = cv2.bitwise_and(dark, roi_mask)
    edges = cv2.Canny(gray, p.canny_low, p.canny_high)
    edges = cv2.bitwise_and(edges, roi_mask)

    roi_pixels = float(np.count_nonzero(roi_mask))
    coverage = float(np.count_nonzero(dark)) / roi_pixels if roi_pixels else 0.0

    # --- red marker (HSV first, template fallback) ---
    bgr_roi = bgr[roi_y0:, :]
    box, red_mask = detect_red_marker_hsv(bgr_roi, p)
    target_source = "hsv" if box else ""
    if box is None and template_bgr is not None:
        box, _score = detect_template(bgr_roi, template_bgr, p)
        target_source = "template" if box else ""
    target_box = None
    if box is not None:
        target_box = (box[0], box[1] + roi_y0, box[2], box[3])

    stages = {}
    if keep_stages:
        stages = {
            "gray": gray, "dark_mask": dark, "canny": edges,
            "roi_mask": roi_mask, "red_mask": red_mask,
        }

    # --- lane centre-line ---
    if coverage < p.min_lane_coverage or coverage > p.max_lane_coverage:
        # No line (glare) or flooded mask (shadow): low confidence -> the
        # caller falls back to the IR line sensors, same contract as the
        # pure-Python VisionLaneProcessor.
        return CvPipelineResult(0.0, 0.15, box is not None, target_box,
                                target_source, coverage, stages)

    contours = _filter_lane_contours(dark, p, roi_pixels)
    if not contours:
        # Dark pixels exist but none is lane-shaped (e.g. only a square
        # shadow patch): do not report its centroid as the lane. Low
        # confidence -> caller falls back to the IR line sensors.
        return CvPipelineResult(0.0, 0.15, box is not None, target_box,
                                target_source, coverage, stages)
    # Merge same-lane fragments before fitting (review P1-3): adaptive
    # thresholding turns a wide lane into two equal edge strips, and
    # fitting only contours[0] biased the offset by up to 0.23. Contours
    # at least 60% of the largest kept area are treated as one lane;
    # smaller kept contours are ignored as noise.
    largest = cv2.contourArea(contours[0])
    lane_contours = [c for c in contours if cv2.contourArea(c) >= 0.6 * largest]
    centre_x = _fit_centreline_x(lane_contours, h - 1, dark.shape)
    if centre_x is None:
        # Fall back to the kept contours' centroid (the original method,
        # but restricted to the lane contours: a whole-mask centroid would
        # re-include the shadow blobs the filter just rejected).
        m00 = sum(cv2.moments(c)["m00"] for c in lane_contours)
        if m00 <= 0:
            return CvPipelineResult(0.0, 0.15, box is not None, target_box,
                                    target_source, coverage, stages)
        centre_x = sum(cv2.moments(c)["m10"] for c in lane_contours) / m00

    offset = max(-1.0, min(1.0, (centre_x - w / 2.0) / (w / 2.0)))
    confidence = 0.95 if 0.08 <= coverage <= 0.30 else 0.75
    return CvPipelineResult(offset, confidence, box is not None, target_box,
                            target_source, coverage, stages)
