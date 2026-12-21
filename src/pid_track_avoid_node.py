#!/usr/bin/env python3
"""
ROS 2 Mobile Robot Multimodal Control Node
(Vision Look-Ahead + 4-Ch IR Array PID Line-Tracking & Two-Stage Obstacle Avoidance).

Supports two execution modes:
1. Standard ROS 2 Node Mode (requires rclpy):
   python3 src/pid_track_avoid_node.py --ros-args --params-file config/robot_params.yaml
2. Standalone Self-Test Verification Mode (zero ROS 2 dependency):
   python3 src/pid_track_avoid_node.py --self-test
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
from statistics import median
import math
import sys
import time
from typing import Deque, Tuple


@dataclass
class ControllerParams:
    """Configuration parameters for PID tracking, vision fusion, and safety speed envelope."""

    base_speed_mps: float = 0.25
    max_angular_radps: float = 1.20
    kp: float = 0.45
    ki: float = 0.00
    kd: float = 0.12
    slowdown_distance_m: float = 0.50
    safe_stop_distance_m: float = 0.18
    median_window_size: int = 5
    min_valid_range_m: float = 0.02
    max_valid_range_m: float = 4.00
    vision_fusion_weight: float = 0.35
    vision_min_confidence: float = 0.60
    vision_scale_to_ir: float = 3.0
    input_timeout_s: float = 0.30        # stale range/IR input -> stop
    line_loss_timeout_s: float = 0.50    # mask == 0 this long -> stop
    invalid_range_degrade_samples: int = 3  # consecutive no-echo -> creep speed
    invalid_range_stop_samples: int = 20    # ~1 s at 20 Hz no-echo -> full stop
    invalid_range_creep_ratio: float = 0.30 # fraction of base_speed during creep
    vision_clear_samples: int = 3           # consecutive False frames to clear stop latch


class TrackAvoidController:
    """Hardware-agnostic closed-loop PID tracker with vision look-ahead fusion & ultrasonic safety."""

    # Bit weights from left-outer (bit3) to right-outer (bit0).
    # Negative error -> line is on the left; Positive error -> line is on the right.
    SENSOR_WEIGHTS = (
        (0b1000, -3.0),
        (0b0100, -1.0),
        (0b0010, +1.0),
        (0b0001, +3.0),
    )

    def __init__(self, params: ControllerParams) -> None:
        self.params = params
        self._range_window: Deque[float] = deque(maxlen=max(1, params.median_window_size))
        self._integral_error: float = 0.0
        self._prev_error: float = 0.0
        self._last_valid_error: float = 0.0
        self._invalid_range_streak: int = 0
        self._line_loss_s: float = 0.0
        self._vision_target_latched: bool = False
        self._vision_clear_streak: int = 0

    def reset_state(self) -> None:
        """Reset filter window and PID internal states."""
        self._range_window.clear()
        self._integral_error = 0.0
        self._prev_error = 0.0
        self._last_valid_error = 0.0
        self._invalid_range_streak = 0
        self._line_loss_s = 0.0
        self._vision_target_latched = False
        self._vision_clear_streak = 0

    def update_vision_target(self, detected: bool) -> bool:
        """Latch red-marker stop; require consecutive explicit False frames to clear."""
        if detected:
            self._vision_target_latched = True
            self._vision_clear_streak = 0
        elif self._vision_target_latched:
            self._vision_clear_streak += 1
            if self._vision_clear_streak >= max(1, self.params.vision_clear_samples):
                self._vision_target_latched = False
                self._vision_clear_streak = 0
        return self._vision_target_latched

    @property
    def vision_target_latched(self) -> bool:
        return self._vision_target_latched

    def update_range(self, raw_range_m: float) -> float:
        """Push a new ultrasonic sample (meters) and return the median-filtered distance.

        Invalid samples (no echo: NaN / inf / negative / out of bounds) are
        never treated as "clear path". After a few consecutive invalid
        samples the returned distance degrades inside the slowdown zone so
        the car truly creeps (instead of hitting the >= slowdown_distance_m
        full-cruise branch); after ~1 s of continuous invalid samples it
        returns 0 (full stop) -- a dead/loose sensor or an obstacle inside
        the blind zone must not be crept into forever.
        A single valid sample restores normal operation.
        """
        if math.isfinite(raw_range_m) and self.params.min_valid_range_m <= raw_range_m <= self.params.max_valid_range_m:
            self._range_window.append(raw_range_m)
            self._invalid_range_streak = 0
        else:
            self._invalid_range_streak += 1
            if self._invalid_range_streak >= self.params.invalid_range_stop_samples:
                return 0.0
            if self._invalid_range_streak >= self.params.invalid_range_degrade_samples:
                ratio = max(0.0, min(0.95, self.params.invalid_range_creep_ratio))
                span = self.params.slowdown_distance_m - self.params.safe_stop_distance_m
                return self.params.safe_stop_distance_m + ratio * span
        if not self._range_window:
            ratio = max(0.0, min(0.95, self.params.invalid_range_creep_ratio))
            span = self.params.slowdown_distance_m - self.params.safe_stop_distance_m
            return self.params.safe_stop_distance_m + ratio * span
        return float(median(self._range_window))

    def compute_line_error(self, line_mask: int) -> float:
        """Decode 4-bit active-high black-line mask into lateral position error."""
        active_weights = [w for bit, w in self.SENSOR_WEIGHTS if (line_mask & bit)]
        if not active_weights:
            return self._last_valid_error
        error = sum(active_weights) / len(active_weights)
        self._last_valid_error = error
        return error

    def fuse_lateral_error(
        self,
        line_mask: int,
        vision_offset: float = 0.0,
        vision_confidence: float = 0.0,
    ) -> float:
        """
        Fuse IR lateral error with monocular vision look-ahead offset.
        Automatically falls back to pure IR tracking when vision confidence is low.
        """
        ir_error = self.compute_line_error(line_mask)
        if vision_confidence < self.params.vision_min_confidence:
            return ir_error
        w = max(0.0, min(1.0, self.params.vision_fusion_weight))
        scaled_vision = vision_offset * self.params.vision_scale_to_ir
        fused = (1.0 - w) * ir_error + w * scaled_vision
        self._last_valid_error = fused
        return fused

    def compute_cmd_vel(
        self,
        line_mask: int,
        filtered_distance_m: float,
        dt: float = 0.05,
        vision_offset: float = 0.0,
        vision_confidence: float = 0.0,
        vision_target_stop: bool = False,
    ) -> Tuple[float, float]:
        """
        Compute (linear_x_mps, angular_z_radps) from IR mask, vision telemetry, and obstacle range.
        Right-hand rule: positive angular.z turns left, negative turns right.
        """
        p = self.params
        if filtered_distance_m <= p.safe_stop_distance_m or vision_target_stop:
            return 0.0, 0.0

        # Line-loss timeout: briefly reuse the last error (gaps / crossings),
        # but stop instead of driving blind forever on mask == 0.
        if line_mask == 0:
            self._line_loss_s += dt
            if self._line_loss_s > p.line_loss_timeout_s:
                return 0.0, 0.0
        else:
            self._line_loss_s = 0.0

        # Linear velocity envelope: cruise -> proportional slowdown -> stop
        if filtered_distance_m >= p.slowdown_distance_m:
            linear_x = p.base_speed_mps
        else:
            ratio = (filtered_distance_m - p.safe_stop_distance_m) / max(
                1e-6, (p.slowdown_distance_m - p.safe_stop_distance_m)
            )
            linear_x = p.base_speed_mps * max(0.0, min(1.0, ratio))

        # Discrete positional PID for yaw rate (with optional vision look-ahead fusion)
        error = self.fuse_lateral_error(line_mask, vision_offset, vision_confidence)
        self._integral_error += error * dt
        derivative = (error - self._prev_error) / max(1e-6, dt)
        self._prev_error = error

        # Positive error means line is to the right -> steer right (negative angular.z)
        raw_angular_z = -(
            p.kp * error + p.ki * self._integral_error + p.kd * derivative
        )
        angular_z = max(-p.max_angular_radps, min(p.max_angular_radps, raw_angular_z))
        if abs(angular_z) < 1e-9:
            angular_z = 0.0
        return linear_x, angular_z


def run_self_test() -> int:
    """Execute deterministic closed-loop verification cases."""
    print("[SELF-TEST] Running 9 closed-loop verification scenarios...")
    params = ControllerParams()
    ctrl = TrackAvoidController(params)

    # Case 1: Centered on track (0b0110 -> error 0.0), obstacle far away (1.20 m)
    ctrl.reset_state()
    dist1 = ctrl.update_range(1.20)
    lin1, ang1 = ctrl.compute_cmd_vel(line_mask=0b0110, filtered_distance_m=dist1)
    assert abs(lin1 - 0.250) < 1e-3 and abs(ang1 - 0.0) < 1e-3
    print(
        f"  [PASS] Case 1 (Centered Track, Clear Path)      -> "
        f"linear.x = {lin1:.3f} m/s, angular.z = {ang1:+.3f} rad/s"
    )

    # Case 2: Steady right deviation (0b0010 -> error +1.0, derivative 0 on steady step)
    ctrl.reset_state()
    ctrl._prev_error = 1.0
    dist2 = ctrl.update_range(1.20)
    lin2, ang2 = ctrl.compute_cmd_vel(line_mask=0b0010, filtered_distance_m=dist2)
    assert abs(lin2 - 0.250) < 1e-3 and abs(ang2 - (-0.450)) < 1e-3
    print(
        f"  [PASS] Case 2 (Right Deviation, IR PID Steer)   -> "
        f"linear.x = {lin2:.3f} m/s, angular.z = {ang2:+.3f} rad/s"
    )

    # Case 3: Obstacle inside slowdown zone (0.35 m between 0.18 m and 0.50 m)
    ctrl.reset_state()
    dist3 = ctrl.update_range(0.35)
    lin3, ang3 = ctrl.compute_cmd_vel(line_mask=0b0110, filtered_distance_m=dist3)
    assert 0.10 < lin3 < 0.20 and abs(ang3) < 1e-3
    print(
        f"  [PASS] Case 3 (Obstacle at 0.35m, Slowdown)     -> "
        f"linear.x = {lin3:.3f} m/s, angular.z = {ang3:+.3f} rad/s"
    )

    # Case 4: Obstacle inside emergency stop threshold (0.12 m <= 0.18 m)
    ctrl.reset_state()
    dist4 = ctrl.update_range(0.12)
    lin4, ang4 = ctrl.compute_cmd_vel(line_mask=0b0010, filtered_distance_m=dist4)
    assert lin4 == 0.0 and ang4 == 0.0
    print(
        f"  [PASS] Case 4 (Obstacle at 0.12m, E-Stop)       -> "
        f"linear.x = {lin4:.3f} m/s, angular.z = {ang4:+.3f} rad/s"
    )

    # Case 5: Vision look-ahead right curve fusion (IR centered 0b0110, vision offset +0.50, conf 0.95)
    ctrl.reset_state()
    expected_err5 = 0.35 * (0.50 * 3.0)
    ctrl._prev_error = expected_err5
    dist5 = ctrl.update_range(1.20)
    lin5, ang5 = ctrl.compute_cmd_vel(
        line_mask=0b0110,
        filtered_distance_m=dist5,
        vision_offset=0.50,
        vision_confidence=0.95,
    )
    assert abs(lin5 - 0.250) < 1e-3 and ang5 < -0.20
    print(
        f"  [PASS] Case 5 (Vision Look-Ahead Curve Fusion)  -> "
        f"linear.x = {lin5:.3f} m/s, angular.z = {ang5:+.3f} rad/s"
    )

    # Case 6: Red stop target detected by vision camera -> immediate stop
    ctrl.reset_state()
    dist6 = ctrl.update_range(1.20)
    lin6, ang6 = ctrl.compute_cmd_vel(
        line_mask=0b0110,
        filtered_distance_m=dist6,
        vision_offset=0.0,
        vision_confidence=0.95,
        vision_target_stop=True,
    )
    assert lin6 == 0.0 and ang6 == 0.0
    print(
        f"  [PASS] Case 6 (Vision Red-Marker Stop Trigger)  -> "
        f"linear.x = {lin6:.3f} m/s, angular.z = {ang6:+.3f} rad/s"
    )

    # Case 7: Repeated invalid ultrasonic samples truly creep (not full speed), then stop
    ctrl.reset_state()
    ctrl.update_range(1.20)
    dist7 = 1.20
    for _ in range(3):
        dist7 = ctrl.update_range(float("inf"))
    lin7_creep, _ = ctrl.compute_cmd_vel(line_mask=0b0110, filtered_distance_m=dist7)
    assert 0.0 < lin7_creep < params.base_speed_mps * 0.5, (dist7, lin7_creep)
    for _ in range(params.invalid_range_stop_samples):
        dist7 = ctrl.update_range(float("nan"))
    lin7_stop, ang7_stop = ctrl.compute_cmd_vel(line_mask=0b0110, filtered_distance_m=dist7)
    assert dist7 == 0.0 and lin7_stop == 0.0 and ang7_stop == 0.0
    print(f"  [PASS] Case 7 (Invalid Range Degrade)       -> creep {lin7_creep:.3f} m/s, then stop")

    # Case 8: Sustained line loss (mask == 0) stops the car
    ctrl.reset_state()
    lin8 = ang8 = None
    for _ in range(12):  # 12 * 0.05 s = 0.6 s > 0.5 s timeout
        lin8, ang8 = ctrl.compute_cmd_vel(line_mask=0, filtered_distance_m=1.20, dt=0.05)
    assert lin8 == 0.0 and ang8 == 0.0
    print("  [PASS] Case 8 (Line-Loss Timeout Stop)      -> linear.x = 0.000 m/s")

    # Case 9: Red-marker stop latch resists timeout and single-frame flicker
    ctrl.reset_state()
    assert ctrl.update_vision_target(True) is True
    # Single False flicker must NOT clear the latch
    assert ctrl.update_vision_target(False) is True
    lin9a, ang9a = ctrl.compute_cmd_vel(0b0110, 1.20, vision_target_stop=ctrl.vision_target_latched)
    assert lin9a == 0.0 and ang9a == 0.0
    # Timeout (no update calls) keeps latch asserted
    assert ctrl.vision_target_latched is True
    # Remaining explicit False frames clear the latch
    assert ctrl.update_vision_target(False) is True
    assert ctrl.update_vision_target(False) is False
    lin9b, _ = ctrl.compute_cmd_vel(0b0110, 1.20, vision_target_stop=ctrl.vision_target_latched)
    assert abs(lin9b - params.base_speed_mps) < 1e-3
    print("  [PASS] Case 9 (Vision Stop Latch Debounce)  -> latched on flicker, cleared after 3 False")

    print("[SELF-TEST] All 9/9 verification scenarios passed successfully.")
    return 0


def run_ros2_node() -> None:
    """Start the ROS 2 Humble node when executed in an environment with rclpy."""
    try:
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import Twist, Vector3
        from sensor_msgs.msg import Range
        from std_msgs.msg import Bool, UInt8
    except ImportError as exc:
        sys.stderr.write(
            "[ERROR] ROS 2 Python dependencies (rclpy) not found in current Python environment.\n"
            "  -> Tip 1: Run 'source /opt/ros/humble/setup.bash' and deactivate Conda.\n"
            "  -> Tip 2: Use 'python3 src/pid_track_avoid_node.py --self-test' for offline verification.\n"
        )
        raise SystemExit(1) from exc

    class PidTrackAvoidRosNode(Node):
        def __init__(self) -> None:
            super().__init__("pid_track_avoid_node")
            self.declare_parameter("base_speed_mps", 0.25)
            self.declare_parameter("max_angular_radps", 1.20)
            self.declare_parameter("kp", 0.45)
            self.declare_parameter("ki", 0.00)
            self.declare_parameter("kd", 0.12)
            self.declare_parameter("slowdown_distance_m", 0.50)
            self.declare_parameter("safe_stop_distance_m", 0.18)
            self.declare_parameter("median_window_size", 5)
            self.declare_parameter("vision_fusion_weight", 0.35)
            self.declare_parameter("vision_min_confidence", 0.60)
            self.declare_parameter("input_timeout_s", 0.30)
            self.declare_parameter("line_loss_timeout_s", 0.50)
            self.declare_parameter("invalid_range_degrade_samples", 3)
            self.declare_parameter("invalid_range_stop_samples", 20)
            self.declare_parameter("invalid_range_creep_ratio", 0.30)
            self.declare_parameter("vision_clear_samples", 3)

            params = ControllerParams(
                base_speed_mps=float(self.get_parameter("base_speed_mps").value),
                max_angular_radps=float(self.get_parameter("max_angular_radps").value),
                kp=float(self.get_parameter("kp").value),
                ki=float(self.get_parameter("ki").value),
                kd=float(self.get_parameter("kd").value),
                slowdown_distance_m=float(self.get_parameter("slowdown_distance_m").value),
                safe_stop_distance_m=float(self.get_parameter("safe_stop_distance_m").value),
                median_window_size=int(self.get_parameter("median_window_size").value),
                vision_fusion_weight=float(self.get_parameter("vision_fusion_weight").value),
                vision_min_confidence=float(self.get_parameter("vision_min_confidence").value),
                input_timeout_s=float(self.get_parameter("input_timeout_s").value),
                line_loss_timeout_s=float(self.get_parameter("line_loss_timeout_s").value),
                invalid_range_degrade_samples=int(self.get_parameter("invalid_range_degrade_samples").value),
                invalid_range_stop_samples=int(self.get_parameter("invalid_range_stop_samples").value),
                invalid_range_creep_ratio=float(self.get_parameter("invalid_range_creep_ratio").value),
                vision_clear_samples=int(self.get_parameter("vision_clear_samples").value),
            )
            self.controller = TrackAvoidController(params)
            self.latest_distance_m: float = params.max_valid_range_m
            self.latest_line_mask: int = 0b0110
            self.latest_vision_offset: float = 0.0
            self.latest_vision_conf: float = 0.0
            self.latest_vision_target: bool = False
            self._last_range_t = None
            self._last_ir_t = None
            self._last_vision_t = None
            self._last_target_t = None

            self.create_subscription(Range, "/ultrasonic/range", self._on_range, 10)
            self.create_subscription(UInt8, "/ir/line_mask", self._on_line_mask, 10)
            self.create_subscription(Vector3, "/vision/lane_offset", self._on_vision_offset, 10)
            self.create_subscription(Bool, "/vision/target_flag", self._on_vision_target, 10)
            self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.create_timer(0.05, self._on_control_tick)
            self.get_logger().info("pid_track_avoid_node initialized (IR + Vision + Ultrasonic fusion at 20 Hz).")

        def _on_range(self, msg: Range) -> None:
            self.latest_distance_m = self.controller.update_range(float(msg.range))
            self._last_range_t = time.monotonic()

        def _on_line_mask(self, msg: UInt8) -> None:
            self.latest_line_mask = int(msg.data) & 0x0F
            self._last_ir_t = time.monotonic()

        def _on_vision_offset(self, msg: Vector3) -> None:
            self.latest_vision_offset = float(msg.x)
            self.latest_vision_conf = float(msg.y)
            self._last_vision_t = time.monotonic()

        def _on_vision_target(self, msg: Bool) -> None:
            flag = bool(msg.data)
            self.latest_vision_target = flag
            self.controller.update_vision_target(flag)
            self._last_target_t = time.monotonic()

        def _on_control_tick(self) -> None:
            now = time.monotonic()
            timeout = self.controller.params.input_timeout_s
            def fresh(t):
                return t is not None and (now - t) <= timeout
            # Fail-safe: without fresh ultrasonic + IR input, do not drive.
            # (Previously the node cruised at 20 Hz on stale/default values
            # forever, and the MCU watchdog never fired because $VEL kept
            # arriving.)
            if not (fresh(self._last_range_t) and fresh(self._last_ir_t)):
                twist = Twist()
                self.cmd_pub.publish(twist)
                return
            vision_conf = self.latest_vision_conf if fresh(self._last_vision_t) else 0.0
            # Fail-safe latch: a triggered vision stop stays latched even if
            # the camera/vision node stalls and messages time out.
            vision_target = self.controller.vision_target_latched or (
                self.latest_vision_target if fresh(self._last_target_t) else False
            )
            lin_x, ang_z = self.controller.compute_cmd_vel(
                self.latest_line_mask,
                self.latest_distance_m,
                dt=0.05,
                vision_offset=self.latest_vision_offset,
                vision_confidence=vision_conf,
                vision_target_stop=vision_target,
            )
            twist = Twist()
            twist.linear.x = float(lin_x)
            twist.angular.z = float(ang_z)
            self.cmd_pub.publish(twist)

    rclpy.init()
    node = PidTrackAvoidRosNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="ROS 2 Mobile Robot Multimodal PID Line-Tracking & Obstacle Avoidance Node"
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run standalone closed-loop verification scenarios without ROS 2 installed",
    )
    args, _ = parser.parse_known_args()
    if args.self_test:
        return run_self_test()
    run_ros2_node()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
