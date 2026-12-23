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
    # Lane-vs-shadow discrimination (review rounds 1-3). Shape is judged
    # on the *unclipped* contour: a square shadow in the bottom corner is
    # sliced by the trapezoid ROI edge into a low-solidity trapezoid that
    # mimics a perspective lane, but in the full frame it is still a
    # square. A contour is lane-shaped when it is either
    #   elongated (aspect >= elongated_aspect) and spans a good part of
    #     the ROI height (normal lane, diagonal, adaptive edge strip), or
    #   compact but entering from the bumper: touches the bottom row,
    #     spans most of the ROI height, and shows perspective taper
    #     (bottom rows wider than top rows: wide trapezoid lane), a
    #     narrow bottom entry (L-bend stem), or a strong centre shift
    #     (bend). A compact blob with none of those (rectangle / ellipse /
    #     square shadow, incl. ROI-clipped ones) is rejected, so the
    #     caller falls back to IR instead of steering at a shadow.
    # A single short dash segment is indistinguishable from such a blob
    # and is rejected on purpose; aligned dash pairs are accepted.
    elongated_aspect: float = 1.8        # minAreaRect long/short side
    max_contour_aspect: float = 40.0     # minAreaRect long/short side
    min_elongated_height_ratio: float = 0.60   # of ROI height
    min_compact_height_ratio: float = 0.75     # of ROI height
    min_taper_ratio: float = 1.12        # bottom-row width / top-row width
    max_narrow_entry_width: float = 70.0  # px at the bottom row
    min_centre_shift: float = 50.0       # px, top vs bottom row centres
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


def _contour_profile(cnt: np.ndarray, shape: tuple, y_min: int) -> dict:
    """Row-width / row-centre profile of a filled contour in ROI rows."""
    filled = np.zeros(shape, np.uint8)
    cv2.drawContours(filled, [cnt], -1, 255, cv2.FILLED)
    rows = []
    for y in range(max(0, y_min), shape[0]):
        xs = np.nonzero(filled[y])[0]
        if len(xs) >= 3:
            rows.append((y, float(xs.min()), float(xs.max()),
                         float(xs.mean()), float(len(xs))))
    return {"rows": rows}


def _profile_stats(rows: list) -> dict:
    """Top/bottom quartile widths and centres from a row profile."""
    if not rows:
        return {"top_width": 0.0, "bottom_width": 0.0,
                "top_centre": 0.0, "bottom_centre": 0.0}
    k = max(1, len(rows) // 4)
    top, bottom = rows[:k], rows[-k:]
    return {
        "top_width": float(np.median([r[4] for r in top])),
        "bottom_width": float(np.median([r[4] for r in bottom])),
        "top_centre": float(np.median([r[3] for r in top])),
        "bottom_centre": float(np.median([r[3] for r in bottom])),
    }


def _filter_lane_contours(mask: np.ndarray, params: CvPipelineParams,
                          roi_area: float = 0.0,
                          roi_mask: Optional[np.ndarray] = None) -> list:
    """Contours that could plausibly be the lane (see CvPipelineParams).

    `mask` is the full-frame dark mask *before* trapezoid clipping, so a
    shadow sliced by the ROI edge is judged by its true shape; contours
    must still overlap the ROI to count. roi_area is the trapezoid ROI's
    pixel count (min_contour_area_ratio is a fraction of the ROI).
    """
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if roi_area <= 0:
        roi_area = float(np.count_nonzero(roi_mask)) if roi_mask is not None \
            else float(mask.size)
    height = mask.shape[0]
    roi_y0 = int(height * params.roi_top_ratio)
    roi_height = max(1, height - roi_y0)

    kept, dash_candidates = [], []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < params.min_contour_area_ratio * roi_area:
            continue
        if roi_mask is not None:
            filled = np.zeros(mask.shape, np.uint8)
            cv2.drawContours(filled, [cnt], -1, 255, cv2.FILLED)
            overlap = float(np.count_nonzero(cv2.bitwise_and(filled, roi_mask)))
            if overlap < 0.25 * max(1.0, float(np.count_nonzero(filled))):
                continue  # mostly outside the ROI (wall / top corner)
        (_, _), (w, h), _ = cv2.minAreaRect(cnt)
        short, long_ = min(w, h), max(w, h)
        if short < 1.0 or long_ / short > params.max_contour_aspect:
            continue
        aspect = long_ / short
        x, y, bw, bh = cv2.boundingRect(cnt)
        rows = _contour_profile(cnt, mask.shape, roi_y0)["rows"]
        if not rows:
            continue
        span = rows[-1][0] - rows[0][0] + 1
        touches_bottom = rows[-1][0] >= height - 2
        stats = _profile_stats(rows)

        if aspect >= params.elongated_aspect:
            if span >= params.min_elongated_height_ratio * roi_height:
                kept.append(cnt)
            else:
                dash_candidates.append(cnt)
            continue
        # Compact contour: only a bumper-entering lane shape survives.
        taper = (stats["bottom_width"] / stats["top_width"]
                 if stats["top_width"] > 0 else 0.0)
        centre_shift = abs(stats["bottom_centre"] - stats["top_centre"])
        if (touches_bottom
                and span >= params.min_compact_height_ratio * roi_height
                and (taper >= params.min_taper_ratio
                     or stats["bottom_width"] <= params.max_narrow_entry_width
                     or centre_shift >= params.min_centre_shift)):
            kept.append(cnt)
        elif aspect >= 1.15:
            dash_candidates.append(cnt)

    # Dashed line: two or more short segments, centres aligned, similar
    # widths, together spanning most of the ROI. A lone segment stays
    # rejected -- it cannot be told apart from a shadow blob.
    if len(dash_candidates) >= 2:
        info = []
        for cnt in dash_candidates:
            x, y, bw, bh = cv2.boundingRect(cnt)
            info.append((cnt, x + bw / 2.0, bw, y, y + bh))
        for cnt, cx, bw, y0, y1 in info:
            partners = [o for o in info if o[0] is not cnt
                        and abs(o[1] - cx) <= 30
                        and 0.6 <= o[2] / max(1.0, bw) <= 1.7]
            if partners:
                span = max([y1] + [o[4] for o in partners]) \
                    - min([y0] + [o[3] for o in partners])
                if span >= params.min_compact_height_ratio * roi_height:
                    kept.append(cnt)
    kept.sort(key=cv2.contourArea, reverse=True)
    return kept


def _merge_lane_fragments(contours: list, frame_width: int) -> list:
    """Pick the primary lane contour and merge only same-lane fragments.

    Adaptive thresholding splits a wide lane into two narrow edge strips
    (possibly unequal when the ROI clips one, review P1-3); dashed lines
    split into aligned segments. Anything else kept by the filter -- a
    parallel line, a distant blob -- must not be merged into the fit
    (review round 3 #2: area-ratio merging dragged the offset by 0.35).
    Primary = largest area discounted by distance from frame centre, so
    the lane the car is already following wins over a neighbour line.
    """
    def bottom_centre(cnt):
        x, y, bw, bh = cv2.boundingRect(cnt)
        return x + bw / 2.0

    cx = frame_width / 2.0
    primary = max(contours, key=lambda c: cv2.contourArea(c)
                  / (1.0 + abs(bottom_centre(c) - cx) / cx))
    px, py, pw, ph = cv2.boundingRect(primary)
    merged = [primary]
    for cnt in contours:
        if cnt is primary:
            continue
        x, y, bw, bh = cv2.boundingRect(cnt)
        y_overlap = max(0, min(py + ph, y + bh) - max(py, y))
        x_gap = max(0, max(px, x) - min(px + pw, x + bw))
        narrow_strips = pw <= 24 and bw <= 24
        aligned_segments = (abs(bottom_centre(cnt) - bottom_centre(primary)) <= 30
                            and y_overlap <= 0.25 * min(ph, bh))
        if narrow_strips and y_overlap >= 0.5 * min(ph, bh) and x_gap <= 180 \
                and cv2.contourArea(cnt) >= 0.25 * cv2.contourArea(primary):
            merged.append(cnt)
        elif aligned_segments:
            merged.append(cnt)
    return merged


def _fit_centreline_x(contours: list, bottom_y: int,
                      shape: tuple, y_min: int = 0) -> Optional[float]:
    """Row-centre line fit over the lane contour(s) -> x at bottom row.

    Per-row mean x of the filled lane mask (full contours, rows from
    y_min: trapezoid x-clipping must not cut one adaptive edge strip
    short and bias the centre, review P1-3), least-squares over the
    lower 60% of the row span so an L-bend's top arm does not drag the
    extrapolated bumper offset to the wrong side (review P2-5).
    """
    mask = np.zeros(shape, np.uint8)
    cv2.drawContours(mask, contours, -1, 255, cv2.FILLED)
    rows_y, rows_x = [], []
    for y in range(max(0, y_min), shape[0]):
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
    lower = ys >= ys.min() + 0.4 * (ys.max() - ys.min())
    slope, intercept = np.polyfit(ys[lower], xs[lower], 1)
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
    dark_full = dark  # unclipped: contour shape judged before ROI slicing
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

    contours = _filter_lane_contours(dark_full, p, roi_pixels, roi_mask)
    if not contours:
        # Dark pixels exist but none is lane-shaped (e.g. only a square
        # shadow patch): do not report its centroid as the lane. Low
        # confidence -> caller falls back to the IR line sensors.
        return CvPipelineResult(0.0, 0.15, box is not None, target_box,
                                target_source, coverage, stages)
    lane_contours = _merge_lane_fragments(contours, w)
    centre_x = _fit_centreline_x(lane_contours, h - 1, dark.shape, roi_y0)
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
