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
import math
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
    # Lane-vs-shadow discrimination (resolution-normalized ratios).
    # Contours are extracted on the horizontal ROI band (y >= roi_y0,
    # full width, *before* trapezoid side-edge clipping):
    #   - A continuous lane extending to the top of the frame (y = 0) is
    #     not penalised by pixels above the horizon for ROI overlap or
    #     aspect ratio.
    #   - A square/blob shadow near the bottom corner is still unclipped
    #     by the trapezoid side edges and judged by its true shape.
    # A contour is lane-shaped when it is either:
    #   1) elongated (aspect >= elongated_aspect), not a horizontal bar
    #      (major axis >= min_elongated_angle_deg from horizontal), and
    #      spanning >= min_elongated_height_ratio of the ROI height, or
    #   2) compact but entering from the bumper and reaching the ROI top,
    #      with linear perspective taper (rejecting domed/elliptical
    #      shadows), narrow bottom entry (L-bend stem), or strong centre
    #      shift (bend).
    # Aligned dash pairs (vertical or diagonal) together spanning the ROI
    # are accepted; lone compact blobs and horizontal shadow bars stay
    # rejected so the caller falls back to IR.
    elongated_aspect: float = 1.8          # minAreaRect long/short side
    max_contour_aspect: float = 40.0       # minAreaRect long/short side
    min_elongated_angle_deg: float = 20.0  # long-axis angle from horizontal
    min_elongated_height_ratio: float = 0.60   # of ROI height
    min_compact_height_ratio: float = 0.75     # of ROI height
    min_taper_ratio: float = 1.12              # bottom-row width / top-row width
    max_taper_bulge_ratio: float = 0.15        # mid-width bulge over linear taper
    max_narrow_entry_width_ratio: float = 0.11  # fraction of frame width (~70px @ 640)
    min_centre_shift_ratio: float = 0.08        # fraction of frame width (~51px @ 640)
    max_compact_bottom_width_ratio: float = 0.38  # fraction of frame width (~243px @ 640)
    max_dash_width_ratio: float = 0.22          # fraction of frame width (~140px @ 640)
    dash_align_tol_ratio: float = 0.07          # fraction of frame width (~45px @ 640)
    adaptive_strip_max_width_ratio: float = 0.055  # minAreaRect short side / W
    adaptive_strip_max_gap_ratio: float = 0.30     # max horizontal gap / W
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


def _scaled_odd_kernel(ref_dim: int, base_k: int, base_dim: int, min_k: int = 3) -> int:
    """Scale a kernel/window size proportionally to frame dimension (odd >= min_k)."""
    k = max(min_k, int(round(ref_dim * base_k / base_dim)))
    return k | 1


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
        block = _scaled_odd_kernel(gray.shape[1], 51, 640, min_k=11)
        mask = cv2.adaptiveThreshold(
            gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, block, 10
        )
    else:
        _, mask = cv2.threshold(
            gray, params.dark_luma_threshold, 255, cv2.THRESH_BINARY_INV
        )
    return mask


def _contour_geometry(cnt: np.ndarray) -> tuple:
    """Return (short_side, long_side, aspect, long_axis_angle_from_horiz_deg)."""
    rect = cv2.minAreaRect(cnt)
    (_, _), (w, h), _ = rect
    short, long_ = min(w, h), max(w, h)
    aspect = long_ / short if short >= 1.0 else float("inf")
    box = cv2.boxPoints(rect)
    v1 = box[1] - box[0]
    v2 = box[2] - box[1]
    v_long = v1 if float(np.hypot(v1[0], v1[1])) >= float(np.hypot(v2[0], v2[1])) else v2
    angle_deg = math.degrees(math.atan2(abs(float(v_long[1])), abs(float(v_long[0]))))
    return float(short), float(long_), float(aspect), float(angle_deg)


def _contour_profile(cnt: np.ndarray, shape: tuple, y_min: int) -> dict:
    """Row-width / row-centre profile of a filled contour in ROI rows."""
    filled = np.zeros(shape, np.uint8)
    cv2.drawContours(filled, [cnt], -1, 255, cv2.FILLED)
    min_row_px = max(2, int(round(shape[1] * 3 / 640)))
    rows = []
    for y in range(max(0, y_min), shape[0]):
        xs = np.nonzero(filled[y])[0]
        if len(xs) >= min_row_px:
            xmin = float(xs.min())
            xmax = float(xs.max())
            rows.append((y, xmin, xmax, 0.5 * (xmin + xmax), xmax - xmin + 1.0))
    return {"rows": rows}


def _profile_stats(rows: list) -> dict:
    """Top/mid/bottom quartile widths, centres, and slope from a row profile."""
    if not rows:
        return {
            "top_width": 0.0, "mid_width": 0.0, "bottom_width": 0.0,
            "median_width": 0.0, "top_centre": 0.0, "bottom_centre": 0.0,
            "mid_centre": 0.0, "top_y": 0.0, "bottom_y": 0.0, "slope": 0.0,
        }
    n = len(rows)
    k = max(1, n // 4)
    top = rows[:k]
    bottom = rows[-k:]
    mid_start = max(0, (n - k) // 2)
    mid = rows[mid_start:mid_start + k]
    top_c = float(np.median([r[3] for r in top]))
    bot_c = float(np.median([r[3] for r in bottom]))
    top_y_med = float(np.median([r[0] for r in top]))
    bot_y_med = float(np.median([r[0] for r in bottom]))
    dy = max(1.0, bot_y_med - top_y_med)
    return {
        "top_width": float(np.median([r[4] for r in top])),
        "mid_width": float(np.median([r[4] for r in mid])),
        "bottom_width": float(np.median([r[4] for r in bottom])),
        "median_width": float(np.median([r[4] for r in rows])),
        "top_centre": top_c,
        "bottom_centre": bot_c,
        "mid_centre": float(np.median([r[3] for r in rows])),
        "top_y": float(rows[0][0]),
        "bottom_y": float(rows[-1][0]),
        "slope": (bot_c - top_c) / dy,
    }


def _dashes_aligned(a: dict, b: dict, tol_x: float) -> bool:
    """True if two dash segments lie along a common vertical or diagonal lane."""
    upper, lower = (a, b) if a["mid_y"] <= b["mid_y"] else (b, a)
    y_overlap = max(0.0, min(upper["y1"], lower["y1"]) - max(upper["y0"], lower["y0"]))
    if y_overlap > 0.25 * min(upper["span"], lower["span"]):
        return False
    w_ratio = lower["median_width"] / max(1.0, upper["median_width"])
    if not (0.5 <= w_ratio <= 2.0):
        return False
    dy_gap = max(1.0, lower["y0"] - upper["y1"])
    s_u = max(-1.5, min(1.5, upper["slope"]))
    s_l = max(-1.5, min(1.5, lower["slope"]))
    if abs(s_u - s_l) > 0.75:
        return False
    pred_lower_top = upper["bottom_centre"] + s_u * dy_gap
    pred_upper_bot = lower["top_centre"] - s_l * dy_gap
    if abs(pred_lower_top - lower["top_centre"]) > tol_x:
        return False
    if abs(pred_upper_bot - upper["bottom_centre"]) > tol_x:
        return False
    dx_chord = abs(lower["mid_x"] - upper["mid_x"])
    dy_chord = max(1.0, lower["mid_y"] - upper["mid_y"])
    if dx_chord / dy_chord > 1.6:
        return False
    return True


def _contour_dash_descriptor(cnt: np.ndarray, shape: tuple, y_min: int) -> Optional[dict]:
    """Summary descriptor used for dash-pair alignment and merging."""
    rows = _contour_profile(cnt, shape, y_min)["rows"]
    if not rows:
        return None
    stats = _profile_stats(rows)
    y0, y1 = float(rows[0][0]), float(rows[-1][0])
    return {
        "cnt": cnt,
        "y0": y0,
        "y1": y1,
        "span": y1 - y0 + 1.0,
        "mid_y": 0.5 * (y0 + y1),
        "mid_x": stats["mid_centre"],
        "top_centre": stats["top_centre"],
        "bottom_centre": stats["bottom_centre"],
        "median_width": stats["median_width"],
        "slope": stats["slope"],
    }


def _filter_lane_contours(mask: np.ndarray, params: CvPipelineParams,
                          roi_area: float = 0.0,
                          roi_mask: Optional[np.ndarray] = None) -> list:
    """Contours that could plausibly be the lane (see CvPipelineParams).

    Contours are extracted on the horizontal ROI band `mask[roi_y0:, :]`
    (full width, *before* trapezoid side-edge clipping) and shifted back
    to full-frame coordinates. That way:
      - a continuous lane extending up to y=0 is not penalised in ROI
        overlap or aspect ratio by pixels above the horizon, while
      - a corner shadow is still unclipped by the trapezoid side edges
        and judged by its true shape.
    """
    height, width = mask.shape[:2]
    roi_y0 = int(height * params.roi_top_ratio)
    roi_height = max(1, height - roi_y0)

    band = mask[roi_y0:, :]
    raw_contours, _ = cv2.findContours(band, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    shift = np.array([[[0, roi_y0]]], dtype=np.int32)
    contours = [cnt + shift for cnt in raw_contours]

    if roi_area <= 0:
        roi_area = float(np.count_nonzero(roi_mask)) if roi_mask is not None \
            else float(band.size)

    bottom_tol = max(2, int(round(height * 2 / 480)))
    top_tol = max(2.0, 0.12 * roi_height)
    max_narrow_entry_px = params.max_narrow_entry_width_ratio * width
    min_centre_shift_px = params.min_centre_shift_ratio * width
    max_compact_bottom_px = params.max_compact_bottom_width_ratio * width
    max_dash_width_px = params.max_dash_width_ratio * width
    dash_tol_x = params.dash_align_tol_ratio * width

    kept, dash_candidates = [], []
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < params.min_contour_area_ratio * roi_area:
            continue
        if roi_mask is not None:
            filled = np.zeros(mask.shape, np.uint8)
            cv2.drawContours(filled, [cnt], -1, 255, cv2.FILLED)
            band_pixels = float(np.count_nonzero(filled))
            overlap = float(np.count_nonzero(cv2.bitwise_and(filled, roi_mask)))
            if overlap < 0.25 * max(1.0, band_pixels):
                continue  # mostly outside the trapezoid ROI (corner/wall)
        short, long_, aspect, angle_deg = _contour_geometry(cnt)
        if short < 1.0 or aspect > params.max_contour_aspect:
            continue
        rows = _contour_profile(cnt, mask.shape, roi_y0)["rows"]
        if not rows:
            continue
        span = rows[-1][0] - rows[0][0] + 1
        touches_bottom = rows[-1][0] >= height - bottom_tol
        touches_roi_top = rows[0][0] <= roi_y0 + top_tol
        stats = _profile_stats(rows)

        # Reject horizontal shadow bars / crossbars regardless of span.
        is_horizontal_bar = (aspect >= 1.5 and angle_deg < params.min_elongated_angle_deg)
        if is_horizontal_bar:
            continue

        if aspect >= params.elongated_aspect:
            if span >= params.min_elongated_height_ratio * roi_height:
                kept.append(cnt)
            elif stats["median_width"] <= max_dash_width_px and span >= 0.15 * roi_height:
                dash_candidates.append(cnt)
            continue

        # Compact contour: only a bumper-entering lane that reaches the
        # ROI top survives (linear perspective taper, narrow stem entry,
        # or strong curve centre shift). Domed/elliptical bottom-touching
        # shadows are rejected by both touches_roi_top and the taper bulge
        # check (an ellipse bulges strongly convexly in the middle rows).
        taper = (stats["bottom_width"] / stats["top_width"]
                 if stats["top_width"] > 0 else 0.0)
        centre_shift = abs(stats["bottom_centre"] - stats["top_centre"])
        linear_mid = 0.5 * (stats["top_width"] + stats["bottom_width"])
        taper_delta = max(1.0, stats["bottom_width"] - stats["top_width"])
        taper_bulge = (stats["mid_width"] - linear_mid) / taper_delta
        valid_taper = (
            taper >= params.min_taper_ratio
            and taper_bulge <= params.max_taper_bulge_ratio
            and stats["bottom_width"] <= max_compact_bottom_px
        )
        valid_narrow = stats["bottom_width"] <= max_narrow_entry_px
        valid_shift = (
            centre_shift >= min_centre_shift_px
            and stats["bottom_width"] <= max_compact_bottom_px
        )
        if (touches_bottom
                and touches_roi_top
                and span >= params.min_compact_height_ratio * roi_height
                and (valid_taper or valid_narrow or valid_shift)):
            kept.append(cnt)
        elif (stats["median_width"] <= max_dash_width_px
                and span >= 0.15 * roi_height
                and not (aspect >= 1.3 and angle_deg < 25.0)):
            dash_candidates.append(cnt)

    # Dashed line: two or more aligned segments (vertical or diagonal)
    # together spanning most of the ROI. A lone segment stays rejected --
    # it cannot be told apart from a shadow blob.
    if dash_candidates:
        kept_ids = {id(c) for c in kept}
        all_dash_pool = []
        for c in dash_candidates:
            d = _contour_dash_descriptor(c, mask.shape, roi_y0)
            if d is not None:
                all_dash_pool.append(d)
        # Also allow a short dash segment to pair with an already-kept
        # dash-width contour (e.g. unequal dash lengths).
        for c in kept:
            d = _contour_dash_descriptor(c, mask.shape, roi_y0)
            if d is not None and d["median_width"] <= max_dash_width_px:
                all_dash_pool.append(d)
        for desc in all_dash_pool:
            if id(desc["cnt"]) in kept_ids:
                continue
            partners = [o for o in all_dash_pool
                        if o["cnt"] is not desc["cnt"]
                        and _dashes_aligned(desc, o, dash_tol_x)]
            if partners:
                combined_span = max([desc["y1"]] + [o["y1"] for o in partners]) \
                    - min([desc["y0"]] + [o["y0"] for o in partners]) + 1.0
                if combined_span >= params.min_compact_height_ratio * roi_height:
                    kept.append(desc["cnt"])
                    kept_ids.add(id(desc["cnt"]))

    kept.sort(key=cv2.contourArea, reverse=True)
    return kept


def _is_dark_interior_pair(cnt_a: np.ndarray, cnt_b: np.ndarray,
                           gray: np.ndarray, y_min: int) -> bool:
    """True when the horizontal gap between two narrow strips is dark lane interior.

    Distinguishes two adaptive-threshold edge strips of ONE wide dark lane
    (dark interior between them) from two separate thin parallel lines
    (bright floor between them).
    """
    h, w = gray.shape[:2]
    mask_a = np.zeros((h, w), np.uint8)
    mask_b = np.zeros((h, w), np.uint8)
    cv2.drawContours(mask_a, [cnt_a], -1, 255, cv2.FILLED)
    cv2.drawContours(mask_b, [cnt_b], -1, 255, cv2.FILLED)

    margin = max(6, int(round(0.03 * w)))
    pad = max(2, int(round(0.004 * w)))
    strip_vals, gap_vals, outer_vals = [], [], []
    valid_rows = 0
    for y in range(max(0, y_min), h):
        xa = np.nonzero(mask_a[y])[0]
        xb = np.nonzero(mask_b[y])[0]
        if len(xa) == 0 or len(xb) == 0:
            continue
        if xa.min() <= xb.min():
            xl, xr = xa, xb
        else:
            xl, xr = xb, xa
        g0 = int(xl.max()) + pad
        g1 = int(xr.min()) - pad
        if g1 <= g0:
            continue
        valid_rows += 1
        strip_vals.append(gray[y, xl])
        strip_vals.append(gray[y, xr])
        gap_vals.append(gray[y, g0:g1])
        ol0 = max(0, int(xl.min()) - margin)
        ol1 = max(0, int(xl.min()) - pad)
        if ol1 > ol0:
            outer_vals.append(gray[y, ol0:ol1])
        or0 = min(w, int(xr.max()) + pad)
        or1 = min(w, int(xr.max()) + margin)
        if or1 > or0:
            outer_vals.append(gray[y, or0:or1])

    min_rows = max(3, int(round((h - y_min) * 5 / 192)))
    if valid_rows < min_rows or not gap_vals or not outer_vals:
        return False
    strip_med = float(np.median(np.concatenate(strip_vals)))
    gap_med = float(np.median(np.concatenate(gap_vals)))
    outer_med = float(np.median(np.concatenate(outer_vals)))
    contrast = outer_med - strip_med
    if contrast < 20.0:
        return False
    return gap_med <= strip_med + 0.35 * contrast


def _collect_adaptive_strip_candidates(mask: np.ndarray, params: CvPipelineParams,
                                       roi_mask: Optional[np.ndarray]) -> list:
    """Narrow elongated strips in the ROI band that at least touch the ROI.

    An eccentric wide lane under adaptive thresholding can place its outer
    edge strip near the trapezoid boundary (< 25% overlap with roi_mask);
    providing it as a candidate companion lets _merge_lane_fragments pair
    it iff the pixels between the two strips are truly dark lane interior.
    """
    height, width = mask.shape[:2]
    roi_y0 = int(height * params.roi_top_ratio)
    roi_height = max(1, height - roi_y0)
    band = mask[roi_y0:, :]
    raw_contours, _ = cv2.findContours(band, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    shift = np.array([[[0, roi_y0]]], dtype=np.int32)
    max_strip_w = params.adaptive_strip_max_width_ratio * width

    strips = []
    for raw in raw_contours:
        cnt = raw + shift
        short, _long, aspect, angle_deg = _contour_geometry(cnt)
        if short < 1.0 or short > max_strip_w or aspect < params.elongated_aspect:
            continue
        if angle_deg < params.min_elongated_angle_deg:
            continue
        x, y, bw, bh = cv2.boundingRect(cnt)
        if bh < 0.30 * roi_height:
            continue
        if roi_mask is not None:
            filled = np.zeros(mask.shape, np.uint8)
            cv2.drawContours(filled, [cnt], -1, 255, cv2.FILLED)
            if np.count_nonzero(cv2.bitwise_and(filled, roi_mask)) == 0:
                continue
        strips.append(cnt)
    return strips


def _merge_lane_fragments(contours: list, frame_width: int,
                          params: Optional[CvPipelineParams] = None,
                          gray: Optional[np.ndarray] = None,
                          y_min: int = 0,
                          adaptive_candidates: Optional[list] = None) -> list:
    """Pick the primary lane contour and merge only same-lane fragments.

    1) Aligned dash segments (vertical or diagonal) belonging to the
       primary lane are chained together.
    2) In adaptive mode, a wide dark lane splits into two narrow edge
       strips; a companion strip is merged *only* when the pixels between
       the two strips in `gray` are actually dark lane interior (never
       merging two separate thin parallel lines on bright floor).
    Primary = largest area discounted by distance from frame centre, so
    the lane the car is already following wins over a neighbour line.
    """
    p = params or CvPipelineParams()
    shape = gray.shape[:2] if gray is not None else (max(1, y_min * 2), frame_width)

    def bottom_centre(cnt):
        x, _y, bw, _bh = cv2.boundingRect(cnt)
        return x + bw / 2.0

    cx = frame_width / 2.0
    primary = max(contours, key=lambda c: cv2.contourArea(c)
                  / (1.0 + abs(bottom_centre(c) - cx) / cx))

    dash_tol_x = p.dash_align_tol_ratio * frame_width
    desc_map = {}
    for c in contours:
        d = _contour_dash_descriptor(c, shape, y_min)
        if d is not None:
            desc_map[id(c)] = d

    # 1. Chain aligned dash segments with primary
    merged = [primary]
    merged_ids = {id(primary)}
    changed = True
    while changed:
        changed = False
        for cnt in contours:
            if id(cnt) in merged_ids or id(cnt) not in desc_map:
                continue
            cand_d = desc_map[id(cnt)]
            if any(id(m) in desc_map and _dashes_aligned(desc_map[id(m)], cand_d, dash_tol_x)
                   for m in merged):
                merged.append(cnt)
                merged_ids.add(id(cnt))
                changed = True

    # 2. Adaptive dual-strip pairing (verified by dark interior in gray)
    if p.threshold_mode == "adaptive" and gray is not None:
        max_strip_w = p.adaptive_strip_max_width_ratio * frame_width
        max_gap = p.adaptive_strip_max_gap_ratio * frame_width
        pool = list(contours)
        if adaptive_candidates:
            # Avoid adding duplicate contours already in `contours` (compare bbox+area)
            existing_sig = {(cv2.boundingRect(c), int(cv2.contourArea(c))) for c in pool}
            for c in adaptive_candidates:
                sig = (cv2.boundingRect(c), int(cv2.contourArea(c)))
                if sig not in existing_sig:
                    pool.append(c)
                    existing_sig.add(sig)

        base_segments = list(merged)
        for seg in base_segments:
            seg_short, _, _, _ = _contour_geometry(seg)
            if seg_short > max_strip_w:
                continue
            sx, sy, sw, sh = cv2.boundingRect(seg)
            seg_area = cv2.contourArea(seg)
            best_partner = None
            best_gap = float("inf")
            for cnt in pool:
                if id(cnt) in merged_ids:
                    continue
                c_short, _, _, _ = _contour_geometry(cnt)
                if c_short > max_strip_w:
                    continue
                x, y, bw, bh = cv2.boundingRect(cnt)
                y_overlap = max(0, min(sy + sh, y + bh) - max(sy, y))
                if y_overlap < 0.45 * min(sh, bh):
                    continue
                x_gap = max(0, max(sx, x) - min(sx + sw, x + bw))
                if x_gap <= 0 or x_gap > max_gap:
                    continue
                if cv2.contourArea(cnt) < 0.20 * seg_area:
                    continue
                if _is_dark_interior_pair(seg, cnt, gray, y_min):
                    if x_gap < best_gap:
                        best_gap = x_gap
                        best_partner = cnt
            if best_partner is not None:
                merged.append(best_partner)
                merged_ids.add(id(best_partner))

    return merged


def _fit_centreline_x(contours: list, bottom_y: int,
                      shape: tuple, y_min: int = 0) -> Optional[float]:
    """Row-centre line fit over the lane contour(s) -> x at bottom row.

    Per-row midpoint `0.5 * (xmin + xmax)` of the filled lane mask (rows
    from y_min), least-squares over the lower 60% of the row span so an
    L-bend's top arm does not drag the extrapolated bumper offset to the
    wrong side. Midpoint (rather than pixel mean) keeps two adaptive edge
    strips unbiased even if one strip is slightly thicker than the other.
    """
    mask = np.zeros(shape, np.uint8)
    cv2.drawContours(mask, contours, -1, 255, cv2.FILLED)
    min_row_px = max(2, int(round(shape[1] * 3 / 640)))
    roi_height = max(1, shape[0] - max(0, y_min))
    rows_y, rows_x = [], []
    for y in range(max(0, y_min), shape[0]):
        xs = np.nonzero(mask[y])[0]
        if len(xs) >= min_row_px:
            rows_y.append(y)
            rows_x.append(0.5 * (float(xs.min()) + float(xs.max())))
    min_fit_rows = max(4, int(round(roi_height * 5 / 192)))
    if len(rows_y) < min_fit_rows:
        return None
    ys = np.asarray(rows_y, float)
    xs = np.asarray(rows_x, float)
    if ys.max() - ys.min() < 0.15 * roi_height:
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
    open_k = _scaled_odd_kernel(bgr_roi.shape[1], 5, 640, min_k=3)
    red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, np.ones((open_k, open_k), np.uint8))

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
    k = _scaled_odd_kernel(min(w, h), 5, 480, min_k=3)

    roi_mask = trapezoid_roi_mask(w, h, p)
    gray_full = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray_full, (k, k), 0)
    dark = threshold_dark(gray, p)
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((k, k), np.uint8))
    dark_full = dark  # unclipped: contour shape judged before trapezoid side slicing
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
    # Adaptive thresholding fires mainly along lane edges (hollowing out
    # wide interiors), so its foreground coverage is naturally lower than
    # fixed/Otsu for the same physical lane near the trapezoid boundary.
    min_cov = p.min_lane_coverage * (0.65 if p.threshold_mode == "adaptive" else 1.0)
    if coverage < min_cov or coverage > p.max_lane_coverage:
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
    adaptive_pool = (
        _collect_adaptive_strip_candidates(dark_full, p, roi_mask)
        if p.threshold_mode == "adaptive"
        else None
    )
    lane_contours = _merge_lane_fragments(
        contours, w, p, gray=gray, y_min=roi_y0, adaptive_candidates=adaptive_pool
    )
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
