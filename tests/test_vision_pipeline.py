"""Pytest suite for src/vision_cv_pipeline.py (synthetic frames).

Run:  pip install opencv-python-headless numpy pytest
      python -m pytest tests/test_vision_pipeline.py -v

These are synthetic-image tests: they pin the pipeline's behaviour
(geometry, thresholds, filters), they do NOT measure real-camera
accuracy. Real-frame numbers come from tools/vision_eval.py on
self-captured frames in tests/data/vision/.
"""

import os
import shutil
import subprocess
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from vision_cv_pipeline import (  # noqa: E402
    CvPipelineParams,
    _filter_lane_contours,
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


def test_square_shadow_inside_roi_does_not_pull_offset():
    # Regression (review P0#4): a 160x160 dark square fully inside the ROI
    # is larger than the lane contour; the old aspect filter kept it and
    # contours[0] dragged the offset to -0.998 at confidence 0.75.
    frame = make_frame(lane=(300, 340), shadow=(90, 300, 250, 460))
    r = process_bgr_frame(frame)
    assert abs(r.lane_offset) < 0.08
    assert r.confidence >= 0.60


def test_square_shadow_right_of_lane_does_not_pull_offset():
    frame = make_frame(lane=(300, 340), shadow=(390, 300, 550, 460))
    r = process_bgr_frame(frame)
    assert abs(r.lane_offset) < 0.08


def test_two_square_shadows_multi_contour_lane_still_centred():
    frame = make_frame(lane=(300, 340), shadow=(80, 340, 180, 440))
    cv2.rectangle(frame, (460, 340), (560, 440), (70, 70, 70), -1)
    r = process_bgr_frame(frame)
    assert abs(r.lane_offset) < 0.08
    assert r.confidence >= 0.60


def test_only_square_shadow_is_low_confidence():
    # No lane-shaped contour at all: report low confidence (IR fallback)
    # instead of the shadow's centroid as a lane offset.
    frame = make_frame(lane=None, shadow=(90, 300, 250, 460))
    r = process_bgr_frame(frame)
    assert r.confidence < 0.60
    assert r.lane_offset == 0.0


def test_filter_lane_contours_rejects_square_keeps_lane():
    mask = np.zeros((H, W), np.uint8)
    cv2.rectangle(mask, (90, 300), (250, 460), 255, -1)    # square shadow
    cv2.rectangle(mask, (300, 288), (340, 479), 255, -1)   # elongated lane
    kept = _filter_lane_contours(mask, CvPipelineParams())
    assert len(kept) == 1
    x, _y, w, _h = cv2.boundingRect(kept[0])
    assert x >= 300 and w <= 45


def test_perspective_trapezoid_lane_not_rejected():
    # Regression (review P1-1): near-wide/far-narrow trapezoid lane,
    # aspect ~1.77 (bottom 110px) and ~1.04 (bottom 200px); the old
    # 1.8 lower bound rejected both as "no lane" (confidence 0.15).
    for bottom_half in (55, 100):
        frame = make_frame(lane=None)
        cv2.fillPoly(frame, [np.array([[310, 288], [330, 288],
                                       [320 + bottom_half, H - 1],
                                       [320 - bottom_half, H - 1]])],
                     (25, 25, 25))
        r = process_bgr_frame(frame)
        assert r.confidence >= 0.60
        assert abs(r.lane_offset) < 0.08


def test_l_bend_lane_not_rejected():
    # Regression (review P1-1): 90-degree bend, aspect in the old
    # rejection band; must stay a lane with a sane (near-neutral to
    # rightward) offset, not low-confidence IR fallback.
    frame = make_frame(lane=None)
    cv2.rectangle(frame, (305, 288), (335, H - 1), (25, 25, 25), -1)
    cv2.rectangle(frame, (305, 288), (500, 318), (25, 25, 25), -1)
    r = process_bgr_frame(frame)
    assert r.confidence >= 0.60
    assert abs(r.lane_offset) < 0.05


def test_aligned_dash_pair_not_rejected():
    # Dashed line: aligned short segments together span the ROI.
    frame = make_frame(lane=None)
    cv2.rectangle(frame, (300, 288), (340, 360), (25, 25, 25), -1)
    cv2.rectangle(frame, (300, 390), (340, 479), (25, 25, 25), -1)
    r = process_bgr_frame(frame)
    assert r.confidence >= 0.60
    assert abs(r.lane_offset) < 0.08


def test_single_compact_segment_is_low_confidence():
    # A lone 80x100 segment is indistinguishable from a rectangle
    # shadow (review round 3 #2); safety wins: IR fallback, no offset.
    frame = make_frame(lane=None)
    cv2.rectangle(frame, (280, 340), (360, 440), (25, 25, 25), -1)
    r = process_bgr_frame(frame)
    assert r.confidence < 0.60
    assert r.lane_offset == 0.0


def test_roi_clipped_square_shadow_at_bottom_corner_rejected():
    # Regression (round 3 #1): square sliced by the trapezoid edge used
    # to pass the rescue rule at offset -0.75 / confidence 0.95.
    for x0 in (0, 20, 40, 440, 480):
        frame = make_frame(lane=None, shadow=(x0, 330, x0 + 159, 479))
        r = process_bgr_frame(frame)
        assert r.confidence < 0.60, x0
        assert r.lane_offset == 0.0


def test_rectangle_and_ellipse_shadows_rejected():
    # Regression (round 3 #2): aspect 1.25-1.8 compact shadows.
    frame = make_frame(lane=None, shadow=(250, 340, 310, 430))  # 60x90
    assert process_bgr_frame(frame).confidence < 0.60
    frame = make_frame(lane=None)
    cv2.ellipse(frame, (320, 440), (80, 50), 0, 0, 360, (70, 70, 70), -1)
    assert process_bgr_frame(frame).confidence < 0.60


def test_shadow_beside_lane_not_merged_into_fit():
    # Regression (round 3 #2): area-ratio merging dragged offset +0.35.
    frame = make_frame(lane=(300, 340), shadow=(420, 360, 485, 460))
    r = process_bgr_frame(frame)
    assert abs(r.lane_offset) < 0.08
    # A parallel second line must not merge either.
    frame = make_frame(lane=(300, 340))
    cv2.rectangle(frame, (460, 288), (500, H - 1), (25, 25, 25), -1)
    r = process_bgr_frame(frame)
    assert abs(r.lane_offset) < 0.08


def test_adaptive_eccentric_wide_lane_no_strip_bias():
    # Regression (round 3 #3): xc=480 width=160, true offset +0.50;
    # ROI-clipped right strip used to be dropped, giving +0.27.
    frame = make_frame(lane=(400, 560))
    r = process_bgr_frame(frame, CvPipelineParams(threshold_mode="adaptive"))
    assert r.confidence >= 0.60
    assert abs(r.lane_offset - 0.50) < 0.05


@pytest.mark.parametrize("bottom,top", [(200, 170), (200, 150),
                                        (180, 140), (160, 120)])
def test_gentle_trapezoid_lane_not_rejected(bottom, top):
    # Regression (round 3 #4): mild perspective taper, solidity 0.85+.
    frame = make_frame(lane=None)
    cv2.fillPoly(frame, [np.array([[320 - top // 2, 288],
                                   [320 + top // 2, 288],
                                   [320 + bottom // 2, H - 1],
                                   [320 - bottom // 2, H - 1]])],
                 (25, 25, 25))
    r = process_bgr_frame(frame)
    assert r.confidence >= 0.60
    assert abs(r.lane_offset) < 0.08


def test_thin_diagonal_lane_not_rejected():
    # Regression (review P1-2): 12px diagonal, aspect ~29; the old
    # upper bound of 20 rejected it. Bottom end x=460 -> offset ~0.44.
    frame = make_frame(lane=None)
    cv2.line(frame, (300, 288), (460, H - 1), (25, 25, 25), 12)
    r = process_bgr_frame(frame)
    assert r.confidence >= 0.60
    assert 0.3 < r.lane_offset < 0.55


@pytest.mark.parametrize("width", [80, 120, 160])
def test_adaptive_wide_lane_no_strip_bias(width):
    # Regression (review P1-3): adaptive thresholding turns a wide lane
    # into two edge strips; fitting only one biased the offset by
    # 0.105/0.167/0.230 for these widths. Merged row-centre fit: ~0.
    frame = make_frame(lane=(320 - width // 2, 320 + width // 2))
    r = process_bgr_frame(frame, CvPipelineParams(threshold_mode="adaptive"))
    assert r.confidence >= 0.60
    assert abs(r.lane_offset) < 0.05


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


def test_pure_colour_template_no_false_positive():
    # Regression (review P1#5): TM_CCOEFF_NORMED with a zero-variance
    # template degenerates to score 1.0 on any flat region.
    template = np.full((40, 40, 3), (35, 35, 225), np.uint8)  # solid red
    roi = np.full((int(H * 0.4), W, 3), 235, np.uint8)
    box, score = detect_template(roi, template, CvPipelineParams())
    assert box is None
    assert score < CvPipelineParams().template_threshold


def test_near_zero_variance_template_rejected():
    template = np.full((40, 40, 3), (35, 35, 225), np.uint8)
    template[0, 0] = (36, 36, 224)  # std far below template_min_std
    roi = np.full((int(H * 0.4), W, 3), 235, np.uint8)
    box, _score = detect_template(roi, template, CvPipelineParams())
    assert box is None
    # ...and through the full pipeline it must not invent a target.
    r = process_bgr_frame(make_frame(lane=(300, 340)), template_bgr=template)
    assert not r.target_detected


def test_entrypoint_loads_sibling_pipeline_in_colcon_layout(tmp_path):
    # Regression (review P0#1): under `ros2 run`, entrypoints loads
    # share/smartcar_bringup/src/vision_lane_detector.py by file path; its
    # `from vision_cv_pipeline import ...` only works if that src/ dir is
    # put on sys.path. Simulate the installed layout (no ROS runtime: a
    # stub ament_index_python stands in for get_package_share_directory)
    # in a subprocess so this test file's own sys.path cannot mask it.
    repo = os.path.join(os.path.dirname(__file__), "..")
    site = tmp_path / "site-packages"
    pkg = site / "smartcar_bringup"
    pkg.mkdir(parents=True)
    shutil.copy(os.path.join(repo, "smartcar_bringup", "entrypoints.py"), pkg)
    (pkg / "__init__.py").write_text("")
    share_src = tmp_path / "share" / "smartcar_bringup" / "src"
    share_src.mkdir(parents=True)
    for name in ("vision_lane_detector.py", "vision_cv_pipeline.py"):
        shutil.copy(os.path.join(repo, "src", name), share_src)
    ament = site / "ament_index_python"
    ament.mkdir()
    (ament / "__init__.py").write_text("")
    (ament / "packages.py").write_text(
        "import os\n"
        "def get_package_share_directory(name):\n"
        "    return os.environ['FAKE_SHARE_DIR']\n"
    )
    code = (
        "from smartcar_bringup.entrypoints import _load_src_module\n"
        "_load_src_module('vision_lane_detector', 'vision_lane_detector.py')\n"
        "from vision_cv_pipeline import process_bgr_frame\n"
        "print('entrypoint import ok')\n"
    )
    env = dict(os.environ, PYTHONPATH=str(site),
               FAKE_SHARE_DIR=str(tmp_path / "share" / "smartcar_bringup"))
    proc = subprocess.run([sys.executable, "-c", code], cwd=str(tmp_path),
                          env=env, capture_output=True, text=True, timeout=60)
    assert proc.returncode == 0, proc.stderr
    assert "entrypoint import ok" in proc.stdout


def test_empty_frame_safe():
    r = process_bgr_frame(np.zeros((0, 0, 3), np.uint8))
    assert r.confidence == 0.0 and not r.target_detected
