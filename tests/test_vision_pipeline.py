"""Pytest suite for src/vision_cv_pipeline.py (synthetic frames).

Run:  pip install opencv-python-headless numpy pytest
      python -m pytest tests/test_vision_pipeline.py -v

These are synthetic-image tests: they pin the pipeline's behaviour
(geometry, thresholds, filters), they do NOT measure real-camera
accuracy. Real-frame numbers come from tools/vision_eval.py on
self-captured frames in tests/data/vision/.
"""

import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from vision_cv_pipeline import (  # noqa: E402
    CvPipelineParams,
    detect_template,
    process_bgr_frame,
    trapezoid_roi_mask,
)

W, H = 640, 480


def make_frame(lane=None, red=None, bg=235, shadow=None):
    frame = np.full((H, W, 3), bg, np.uint8)
    if lane is not None:
        cv2.rectangle(frame, (lane[0], int(H * 0.55)), (lane[1], H - 1),
                      (25, 25, 25), -1)
    if shadow is not None:
        cv2.rectangle(frame, (shadow[0], shadow[1]), (shadow[2], shadow[3]),
                      (70, 70, 70), -1)
    if red is not None:
        cv2.rectangle(frame, (red[0], red[1]), (red[2], red[3]),
                      (35, 35, 225), -1)  # BGR red
    return frame


def test_centred_lane_offset_near_zero():
    r = process_bgr_frame(make_frame(lane=(300, 340)))
    assert abs(r.lane_offset) < 0.05
    assert r.confidence >= 0.90
    assert not r.target_detected


def test_right_lane_positive_offset():
    r = process_bgr_frame(make_frame(lane=(460, 500)))
    assert r.lane_offset > 0.4


def test_left_lane_negative_offset():
    r = process_bgr_frame(make_frame(lane=(140, 180)))
    assert r.lane_offset < -0.4


def test_glare_no_lane_low_confidence():
    r = process_bgr_frame(make_frame(lane=None, bg=250))
    assert r.confidence < 0.60  # caller falls back to IR sensors


def test_red_marker_hsv_with_box():
    r = process_bgr_frame(make_frame(lane=(300, 340), red=(80, 330, 170, 430)))
    assert r.target_detected
    assert r.target_source == "hsv"
    x, y, w, h = r.target_box
    assert abs(x - 80) <= 3 and abs(y - 330) <= 3 and w > 80 and h > 90


def test_small_red_speck_rejected_by_contour_filter():
    # A few red pixels (< min area ratio) must not trigger the marker;
    # the old red-pixel-ratio check would also pass here, a large thin
    # red streak is the discriminating case below.
    r = process_bgr_frame(make_frame(lane=(300, 340), red=(80, 330, 88, 338)))
    assert not r.target_detected


def test_thin_red_streak_rejected_by_aspect_filter():
    r = process_bgr_frame(make_frame(lane=(300, 340), red=(40, 340, 600, 352)))
    assert not r.target_detected


@pytest.mark.parametrize("mode", ["fixed", "otsu", "adaptive"])
def test_threshold_modes_find_centred_lane(mode):
    r = process_bgr_frame(make_frame(lane=(300, 340)),
                          CvPipelineParams(threshold_mode=mode))
    assert abs(r.lane_offset) < 0.08
    assert r.confidence >= 0.60


def test_trapezoid_roi_excludes_top_corners():
    mask = trapezoid_roi_mask(W, H, CvPipelineParams())
    assert mask[0, 0] == 0 and mask[0, W - 1] == 0       # horizon corners out
    assert mask[H - 1, 0] == 255 and mask[H - 1, W - 1] == 255  # bumper row in
    assert mask[int(H * 0.6), W // 2] == 255              # centre column in


def test_dark_blob_outside_roi_ignored():
    # Big dark patch in the top-left corner (outside trapezoid) must not
    # pull the offset; lane stays centred.
    frame = make_frame(lane=(300, 340), shadow=(0, 0, 200, 200))
    r = process_bgr_frame(frame)
    assert abs(r.lane_offset) < 0.08


def test_canny_stage_produced():
    r = process_bgr_frame(make_frame(lane=(300, 340)), keep_stages=True)
    assert set(r.stages) == {"gray", "dark_mask", "canny", "roi_mask", "red_mask"}
    assert np.count_nonzero(r.stages["canny"]) > 100  # lane edges exist


def test_template_matching_fallback():
    frame = make_frame(lane=(300, 340))
    # A distinctive non-red sign the HSV path cannot see.
    cv2.rectangle(frame, (90, 340), (150, 400), (200, 120, 30), -1)
    cv2.circle(frame, (120, 370), 16, (240, 240, 240), -1)
    template = frame[340:401, 90:151].copy()
    r = process_bgr_frame(frame, template_bgr=template)
    assert r.target_detected
    assert r.target_source == "template"
    x, y, w, h = r.target_box
    assert abs(x - 90) <= 4 and abs(y - 340) <= 4


def test_template_absent_no_false_positive():
    frame = make_frame(lane=(300, 340))
    template = np.full((60, 60, 3), 128, np.uint8)
    cv2.circle(template, (30, 30), 20, (0, 0, 0), -1)
    box, score = detect_template(frame[int(H * 0.6):], template, CvPipelineParams())
    assert box is None
    assert score < CvPipelineParams().template_threshold


def test_empty_frame_safe():
    r = process_bgr_frame(np.zeros((0, 0, 3), np.uint8))
    assert r.confidence == 0.0 and not r.target_detected
