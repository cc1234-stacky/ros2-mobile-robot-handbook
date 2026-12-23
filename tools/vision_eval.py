#!/usr/bin/env python3
"""Evaluate the OpenCV lane/red-marker pipeline on labelled frames.

Real-data mode (the numbers that may go in a report):
    1. Capture frames with the car camera into tests/data/vision/*.jpg
       (320x240 is plenty; cover strong light / shadow / dashed / curve).
    2. Write tests/data/vision/labels.csv:
           file,lane_offset,target
           frame_001.jpg,0.12,0
           frame_002.jpg,-0.35,1
       lane_offset is the hand-labelled normalized offset [-1, 1],
       target is 1 when a red marker is present.
    3. python3 tools/vision_eval.py
       -> offset MAE, red-marker precision/recall, mean ms/frame, and a
          stage montage (original | dark mask | Canny | overlay) saved
          to tests/data/vision/eval_montage.png

Synthetic mode (no data yet): generates labelled synthetic frames and
runs the same metrics, clearly labelled SYNTHETIC. Synthetic numbers
verify the harness, they are not real-camera accuracy.

    python3 tools/vision_eval.py --synthetic
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from vision_cv_pipeline import CvPipelineParams, process_bgr_frame  # noqa: E402

DATA_DIR = os.path.join(os.path.dirname(__file__), "..", "tests", "data", "vision")


def synthetic_dataset(n: int = 40, seed: int = 7):
    """Labelled synthetic frames: lane sweeps left..right, red on/off."""
    rng = np.random.default_rng(seed)
    items = []
    for i in range(n):
        offset = -0.8 + 1.6 * i / (n - 1)
        frame = np.full((480, 640, 3), 235, np.uint8)
        cx = int(320 + offset * 320)
        cv2.rectangle(frame, (cx - 20, 264), (cx + 20, 479), (25, 25, 25), -1)
        # mild sensor noise so the harness is not trivially perfect
        noise = rng.normal(0, 4, frame.shape[:2])[..., None]
        frame = np.clip(frame.astype(np.float32) + noise, 0, 255).astype(np.uint8)
        target = 1 if i % 3 == 0 else 0
        if target:
            # Place the red marker on the opposite half of the ROI from the
            # lane so synthetic target frames never occlude the black tape.
            if cx < 320:
                cv2.rectangle(frame, (470, 330), (560, 430), (35, 35, 225), -1)
            else:
                cv2.rectangle(frame, (70, 330), (160, 430), (35, 35, 225), -1)
        items.append((f"synthetic_{i:03d}", frame, offset, target))
    return items


def load_real_dataset(data_dir: str):
    labels_path = os.path.join(data_dir, "labels.csv")
    if not os.path.exists(labels_path):
        return None
    items = []
    with open(labels_path, newline="") as f:
        for row in csv.DictReader(f):
            path = os.path.join(data_dir, row["file"])
            frame = cv2.imread(path)
            if frame is None:
                print(f"[warn] cannot read {path}, skipped")
                continue
            items.append((row["file"], frame,
                          float(row["lane_offset"]), int(row["target"])))
    return items or None


def evaluate(items, params, montage_path=None):
    errors, tp, fp, fn = [], 0, 0, 0
    t0 = time.perf_counter()
    montage_rows = []
    for name, frame, true_offset, true_target in items:
        keep = montage_path is not None and len(montage_rows) < 4
        r = process_bgr_frame(frame, params, keep_stages=keep)
        errors.append(abs(r.lane_offset - true_offset))
        if r.target_detected and true_target:
            tp += 1
        elif r.target_detected and not true_target:
            fp += 1
        elif not r.target_detected and true_target:
            fn += 1
        if keep:
            overlay = frame.copy()
            h, w = frame.shape[:2]
            cx = int(w / 2 + r.lane_offset * w / 2)
            cv2.line(overlay, (cx, int(h * 0.6)), (cx, h - 1), (0, 200, 0), 3)
            if r.target_box:
                x, y, bw, bh = r.target_box
                cv2.rectangle(overlay, (x, y), (x + bw, y + bh), (0, 0, 255), 3)
            row = np.hstack([
                cv2.resize(frame, (320, 240)),
                cv2.cvtColor(cv2.resize(r.stages["dark_mask"], (320, 240)),
                             cv2.COLOR_GRAY2BGR),
                cv2.cvtColor(cv2.resize(r.stages["canny"], (320, 240)),
                             cv2.COLOR_GRAY2BGR),
                cv2.resize(overlay, (320, 240)),
            ])
            montage_rows.append(row)
    elapsed_ms = (time.perf_counter() - t0) / len(items) * 1000.0
    precision = tp / (tp + fp) if tp + fp else float("nan")
    recall = tp / (tp + fn) if tp + fn else float("nan")
    if montage_path and montage_rows:
        cv2.imwrite(montage_path, np.vstack(montage_rows))
        print(f"stage montage -> {montage_path}")
    return {
        "n": len(items),
        "offset_mae": float(np.mean(errors)),
        "precision": precision,
        "recall": recall,
        "ms_per_frame": elapsed_ms,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--synthetic", action="store_true",
                        help="run on generated frames (harness check only)")
    parser.add_argument("--data-dir", default=DATA_DIR)
    parser.add_argument("--threshold-mode", default="fixed",
                        choices=["fixed", "otsu", "adaptive"])
    args = parser.parse_args()

    params = CvPipelineParams(threshold_mode=args.threshold_mode)
    if args.synthetic:
        items = synthetic_dataset()
        label = "SYNTHETIC (harness check, not real-camera accuracy)"
        montage = None
    else:
        items = load_real_dataset(args.data_dir)
        if items is None:
            print(f"No labels.csv in {args.data_dir} yet.")
            print("Capture frames + labels.csv there (see module docstring),")
            print("or run with --synthetic to check the harness.")
            return 2
        label = f"real frames from {args.data_dir}"
        montage = os.path.join(args.data_dir, "eval_montage.png")

    m = evaluate(items, params, montage)
    print(f"[{label}] threshold={args.threshold_mode}")
    print(f"  frames          : {m['n']}")
    print(f"  lane offset MAE : {m['offset_mae']:.4f} (normalized [-1,1])")
    print(f"  red precision   : {m['precision']:.3f}")
    print(f"  red recall      : {m['recall']:.3f}")
    print(f"  mean time/frame : {m['ms_per_frame']:.2f} ms")
    if args.synthetic:
        if m["offset_mae"] > 0.03 or m["precision"] < 1.0 or m["recall"] < 1.0:
            print(
                "[FAIL] synthetic harness metric check failed "
                "(expected offset_mae <= 0.03, precision == 1.0, recall == 1.0)",
                file=sys.stderr,
            )
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
