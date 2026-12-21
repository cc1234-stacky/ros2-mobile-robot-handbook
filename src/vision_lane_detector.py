#!/usr/bin/env python3
"""
ROS 2 Monocular Vision Perception Node (ROI Lane Offset & Red Target Marker Detection).

Supports two execution modes:
1. Standard ROS 2 + OpenCV Mode (requires rclpy, cv_bridge, opencv-python):
   python3 src/vision_lane_detector.py --ros-args --params-file config/robot_params.yaml
2. Standalone Self-Test Verification Mode (zero ROS 2 / OpenCV dependency):
   python3 src/vision_lane_detector.py --self-test
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import sys
from typing import List, Sequence, Tuple


@dataclass
class VisionParams:
    """Parameters for bottom-ROI black-lane centroid extraction and red-marker detection."""

    roi_top_ratio: float = 0.60
    dark_luma_threshold: int = 85
    min_lane_coverage: float = 0.03
    max_lane_coverage: float = 0.45
    red_min_r: int = 160
    red_dominance_margin: int = 70
    red_trigger_ratio: float = 0.05


@dataclass
class VisionResult:
    """Normalized lateral lane offset, confidence score, and red-marker flag."""

    lane_offset: float  # [-1.0, +1.0]; negative = lane on left, positive = lane on right
    confidence: float   # [0.0, 1.0]; < 0.60 triggers automatic IR fallback
    target_detected: bool


class VisionLaneProcessor:
    """Pure-algorithmic vision processor usable with both OpenCV arrays and synthetic tests."""

    def __init__(self, params: VisionParams | None = None) -> None:
        self.params = params or VisionParams()

    def process_rgb_frame(
        self, frame: Sequence[Sequence[Tuple[int, int, int]]]
    ) -> VisionResult:
        """
        Process an H x W RGB frame (values 0..255).

        Returns:
            VisionResult with normalized lane_offset in [-1.0, +1.0],
            confidence in [0.0, 1.0], and target_detected boolean.
        """
        height = len(frame)
        if height == 0 or len(frame[0]) == 0:
            return VisionResult(0.0, 0.0, False)
        width = len(frame[0])
        roi_y0 = max(0, min(height - 1, int(height * self.params.roi_top_ratio)))

        dark_x_sum = 0.0
        dark_count = 0
        red_count = 0
        total_roi_pixels = 0

        p = self.params
        for y in range(roi_y0, height):
            row = frame[y]
            for x in range(width):
                r, g, b = row[x]
                total_roi_pixels += 1
                # BT.601 luma approximation
                luma = 0.299 * r + 0.587 * g + 0.114 * b
                if luma < p.dark_luma_threshold:
                    dark_x_sum += x
                    dark_count += 1
                if (
                    r >= p.red_min_r
                    and (r - g) >= p.red_dominance_margin
                    and (r - b) >= p.red_dominance_margin
                ):
                    red_count += 1

        if total_roi_pixels == 0:
            return VisionResult(0.0, 0.0, False)

        lane_coverage = dark_count / total_roi_pixels
        red_ratio = red_count / total_roi_pixels
        target_detected = red_ratio >= p.red_trigger_ratio

        # Reject frames with missing line (overexposure) or excessive shadow flooding
        if lane_coverage < p.min_lane_coverage or lane_coverage > p.max_lane_coverage:
            return VisionResult(0.0, 0.15, target_detected)

        centroid_x = dark_x_sum / dark_count
        half_w = max(1.0, (width - 1) / 2.0)
        offset = max(-1.0, min(1.0, (centroid_x - half_w) / half_w))

        # Confidence peaks around ideal track coverage (~0.10..0.25)
        if 0.08 <= lane_coverage <= 0.30:
            confidence = 0.95
        else:
            confidence = 0.75

        if abs(offset) < 1e-6:
            offset = 0.0
        return VisionResult(offset, confidence, target_detected)


def _make_synthetic_frame(
    width: int = 64,
    height: int = 48,
    bg: Tuple[int, int, int] = (235, 235, 235),
    lane_x_range: Tuple[int, int] | None = None,
    red_box: Tuple[int, int, int, int] | None = None,
) -> List[List[Tuple[int, int, int]]]:
    """Generate a deterministic synthetic RGB test image for offline self-test."""
    frame = [[bg for _ in range(width)] for _ in range(height)]
    if lane_x_range is not None:
        x0, x1 = lane_x_range
        for y in range(int(height * 0.55), height):
            for x in range(max(0, x0), min(width, x1)):
                frame[y][x] = (25, 25, 25)
    if red_box is not None:
        rx0, ry0, rx1, ry1 = red_box
        for y in range(max(0, ry0), min(height, ry1)):
            for x in range(max(0, rx0), min(width, rx1)):
                frame[y][x] = (225, 35, 35)
    return frame


def run_self_test() -> int:
    """Execute 4 deterministic vision perception self-test scenarios."""
    print("[VISION SELF-TEST] Running 4 perception verification scenarios...")
    proc = VisionLaneProcessor()

    # Case 1: Centered black lane on bright white floor
    f1 = _make_synthetic_frame(lane_x_range=(28, 36))
    r1 = proc.process_rgb_frame(f1)
    assert abs(r1.lane_offset) < 0.05 and r1.confidence >= 0.90 and not r1.target_detected
    print(
        f"  [PASS] Case 1 (Centered Lane)             -> "
        f"offset = {r1.lane_offset:+.3f}, conf = {r1.confidence:.2f}, target = {r1.target_detected}"
    )

    # Case 2: Right-shifted curve lane (look-ahead right turn)
    f2 = _make_synthetic_frame(lane_x_range=(44, 52))
    r2 = proc.process_rgb_frame(f2)
    assert r2.lane_offset > 0.45 and r2.confidence >= 0.90 and not r2.target_detected
    print(
        f"  [PASS] Case 2 (Right Curve Look-Ahead)    -> "
        f"offset = {r2.lane_offset:+.3f}, conf = {r2.confidence:.2f}, target = {r2.target_detected}"
    )

    # Case 3: Overexposed / glare frame with no visible lane -> low confidence (triggers IR fallback)
    f3 = _make_synthetic_frame(bg=(250, 250, 250), lane_x_range=None)
    r3 = proc.process_rgb_frame(f3)
    assert r3.confidence < 0.50 and not r3.target_detected
    print(
        f"  [PASS] Case 3 (Glare / Fallback Trigger)  -> "
        f"offset = {r3.lane_offset:+.3f}, conf = {r3.confidence:.2f}, target = {r3.target_detected}"
    )

    # Case 4: Red stop/marker sign inside ROI
    f4 = _make_synthetic_frame(lane_x_range=(28, 36), red_box=(8, 32, 22, 44))
    r4 = proc.process_rgb_frame(f4)
    assert r4.target_detected and r4.confidence >= 0.70
    print(
        f"  [PASS] Case 4 (Red Target Marker)         -> "
        f"offset = {r4.lane_offset:+.3f}, conf = {r4.confidence:.2f}, target = {r4.target_detected}"
    )

    print("[VISION SELF-TEST] All 4/4 vision verification scenarios passed successfully.")
    return 0


def run_ros2_vision_node() -> None:
    """Start live ROS 2 + OpenCV monocular camera perception node."""
    try:
        import cv2
        import numpy as np
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import Vector3
        from std_msgs.msg import Bool
    except ImportError as exc:
        sys.stderr.write(
            "[ERROR] Live vision mode requires ROS 2 (rclpy) and OpenCV (cv2).\n"
            "  -> Tip: Run 'python3 src/vision_lane_detector.py --self-test' for zero-dependency verification.\n"
        )
        raise SystemExit(1) from exc

    class VisionLaneRosNode(Node):
        def __init__(self) -> None:
            super().__init__("vision_lane_detector")
            self.declare_parameter("camera_device_id", 0)
            self.declare_parameter("frame_width", 640)
            self.declare_parameter("frame_height", 480)
            self.declare_parameter("roi_top_ratio", 0.60)
            self.declare_parameter("dark_luma_threshold", 85)

            dev_id = int(self.get_parameter("camera_device_id").value)
            width = int(self.get_parameter("frame_width").value)
            height = int(self.get_parameter("frame_height").value)
            self.roi_top_ratio = float(self.get_parameter("roi_top_ratio").value)
            self.dark_thresh = int(self.get_parameter("dark_luma_threshold").value)

            self.cap = cv2.VideoCapture(dev_id, cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.cap.set(cv2.CAP_PROP_FPS, 30)
            self._read_fail_count = 0
            if not self.cap.isOpened():
                self.get_logger().error(
                    f"Failed to open camera /dev/video{dev_id}; lane detection & red-marker stop are offline."
                )

            # Vector3.x = lane_offset [-1, 1], Vector3.y = confidence [0, 1]
            self.offset_pub = self.create_publisher(Vector3, "/vision/lane_offset", 10)
            self.target_pub = self.create_publisher(Bool, "/vision/target_flag", 10)
            self.create_timer(1.0 / 20.0, self._on_frame_tick)
            self.get_logger().info(f"vision_lane_detector started on /dev/video{dev_id} ({width}x{height} MJPG).")

        def _on_frame_tick(self) -> None:
            ok, bgr = self.cap.read()
            if not ok or bgr is None:
                self._read_fail_count += 1
                if self._read_fail_count == 1 or self._read_fail_count % 20 == 0:
                    self.get_logger().warning(
                        f"Camera read failed ({self._read_fail_count} consecutive frames); publishing stale=none."
                    )
                return
            self._read_fail_count = 0
            h, w = bgr.shape[:2]
            roi = bgr[int(h * self.roi_top_ratio) :, :]
            gray = cv2.GaussianBlur(cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY), (5, 5), 0)
            _, dark_mask = cv2.threshold(gray, self.dark_thresh, 255, cv2.THRESH_BINARY_INV)
            kernel = np.ones((5, 5), np.uint8)
            dark_mask = cv2.morphologyEx(dark_mask, cv2.MORPH_OPEN, kernel)

            coverage = float(np.count_nonzero(dark_mask)) / float(dark_mask.size)
            offset_val, conf_val = 0.0, 0.15
            if 0.03 <= coverage <= 0.45:
                m = cv2.moments(dark_mask)
                if m["m00"] > 0:
                    cx = m["m10"] / m["m00"]
                    offset_val = max(-1.0, min(1.0, (cx - w / 2.0) / (w / 2.0)))
                    conf_val = 0.95 if 0.08 <= coverage <= 0.30 else 0.75

            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            red1 = cv2.inRange(hsv, np.array([0, 110, 90]), np.array([10, 255, 255]))
            red2 = cv2.inRange(hsv, np.array([170, 110, 90]), np.array([180, 255, 255]))
            red_ratio = float(np.count_nonzero(cv2.bitwise_or(red1, red2))) / float(dark_mask.size)

            vec = Vector3()
            vec.x = float(offset_val)
            vec.y = float(conf_val)
            vec.z = 0.0
            self.offset_pub.publish(vec)

            flag = Bool()
            flag.data = bool(red_ratio >= 0.05)
            self.target_pub.publish(flag)

        def destroy_node(self) -> None:
            if self.cap.isOpened():
                self.cap.release()
            super().destroy_node()

    rclpy.init()
    node = VisionLaneRosNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="ROS 2 Monocular Vision Perception Node (Lane Offset & Target Marker)"
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run standalone synthetic vision verification scenarios without ROS 2/OpenCV",
    )
    args, _ = parser.parse_known_args()
    if args.self_test:
        return run_self_test()
    run_ros2_vision_node()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
