#!/usr/bin/env python3
"""Standalone ONNX dense-depth model contract verifier for SmartCar 3D mapping.

This script does NOT bundle or download model weights. It helps a user:
  1. Validate the local .onnx file (suffix, non-empty, optional pinned SHA-256);
  2. Print the measured SHA-256 so it can be pinned via --depth-expected-sha256;
  3. Run one synthetic inference with the same 256x256 ImageNet preprocessing used by
     src/vision_3d_mapper_node.py and validate the raw output semantics
     (inverse_depth vs relative_depth, finite/positive ratio, non-constant).

Usage:
  python3 tools/verify_depth_model.py --model models/depth_anything_v2_vits.onnx
  python3 tools/verify_depth_model.py --model models/depth_anything_v2_vits.onnx \
      --expected-sha256 <sha256> --input-width 256 --input-height 256 \
      --output-kind inverse_depth
"""

from __future__ import annotations

import argparse
import os
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC_DIR = os.path.join(REPO_ROOT, "src")
if SRC_DIR not in sys.path:
    sys.path.insert(0, SRC_DIR)

from vision_3d_mapper_node import (  # noqa: E402
    DEPTH_OUTPUT_KINDS,
    RECOMMENDED_DEPTH_MODELS,
    validate_depth_model_file,
    validate_depth_values,
)


def main() -> int:
    epilog = "Recommended filenames/contracts: " + ", ".join(
        f"{name} ({cfg['input_width']}x{cfg['input_height']}, {cfg['output_kind']})"
        for name, cfg in RECOMMENDED_DEPTH_MODELS.items()
    )
    parser = argparse.ArgumentParser(
        description="Verify an ONNX dense-depth model file, SHA-256, and raw output contract.",
        epilog=epilog,
    )
    parser.add_argument("--model", required=True, help="Path to local .onnx depth model (weights not committed)")
    parser.add_argument("--expected-sha256", default="", help="Optional pinned SHA-256; mismatch fails")
    parser.add_argument("--input-width", type=int, default=256, help="Model input width (default: 256)")
    parser.add_argument("--input-height", type=int, default=256, help="Model input height (default: 256)")
    parser.add_argument(
        "--output-kind",
        choices=DEPTH_OUTPUT_KINDS,
        default="inverse_depth",
        help="Expected raw output semantics: inverse_depth (default) or relative_depth",
    )
    args = parser.parse_args()

    model_ok, actual_sha, model_msg = validate_depth_model_file(args.model, args.expected_sha256)
    if not model_ok:
        print(f"[FAIL] model file check: {model_msg}")
        return 1
    print(f"[OK] {model_msg}")
    print(f"[INFO] measured SHA-256: {actual_sha}")
    if not args.expected_sha256:
        print("[ACTION] Pin this hash when deploying: --depth-expected-sha256 " + actual_sha)

    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        print(f"[ERROR] OpenCV and numpy are required for inference verification: {exc}")
        return 2

    try:
        net = cv2.dnn.readNetFromONNX(args.model)
        # Deterministic non-constant synthetic RGB gradient (same 0..1 + ImageNet normalization as node).
        w_grad = np.linspace(0.0, 1.0, args.input_width, dtype=np.float32)
        h_grad = np.linspace(0.0, 1.0, args.input_height, dtype=np.float32)
        rgb = np.zeros((args.input_height, args.input_width, 3), dtype=np.float32)
        rgb[:, :, 0] = h_grad[:, None]
        rgb[:, :, 1] = w_grad[None, :]
        rgb[:, :, 2] = 0.5 * (h_grad[:, None] + w_grad[None, :])
        mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        std = np.array([0.229, 0.224, 0.225], dtype=np.float32)
        blob = ((rgb - mean) / std).transpose(2, 0, 1)[None, :, :, :].astype(np.float32)
        net.setInput(blob)
        raw = np.asarray(net.forward().squeeze(), dtype=np.float32)
        print(f"[INFO] raw output shape: {tuple(raw.shape)}")
        if raw.ndim != 2:
            print(f"[FAIL] ONNX output must squeeze to a 2-D (H, W) map; got shape {tuple(raw.shape)}")
            return 1
        flat = raw.reshape(-1).tolist()
        out_ok, out_msg, stats = validate_depth_values(flat, args.output_kind)
        print(f"[INFO] raw output stats: {stats}")
        if not out_ok:
            print(f"[FAIL] raw output contract ({args.output_kind}): {out_msg}")
            return 1
        # Mirror the node's post-resize valid-ratio guard (640x480, threshold 0.80).
        raw_resized = cv2.resize(raw, (640, 480), interpolation=cv2.INTER_LINEAR)
        resized_ok, resized_msg, resized_stats = validate_depth_values(
            raw_resized.reshape(-1).tolist(), args.output_kind, min_valid_ratio=0.80
        )
        print(f"[INFO] resized 640x480 output stats: {resized_stats}")
        if not resized_ok:
            print(f"[FAIL] resized output contract ({args.output_kind}): {resized_msg}")
            return 1
        print(f"[PASS] ONNX depth model contract satisfied: {out_msg}")
        return 0
    except Exception as exc:  # cv2.error / ValueError / shape issues
        print(f"[FAIL] ONNX load or inference contract check failed: {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())