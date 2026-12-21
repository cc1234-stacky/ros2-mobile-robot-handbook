#!/usr/bin/env python3
"""
ROS 2 UART Serial Bridge Node ($SENS XOR-Checksummed Telemetry Parser & $VEL Encoder).

Bridges the self-designed SmartCar Carrier V1.0 MCU firmware (/dev/ttyUSB0 @ 115200 bps)
with host ROS 2 topics:
  - Publishes: /ultrasonic/range (sensor_msgs/msg/Range)
  - Publishes: /ir/line_mask     (std_msgs/msg/UInt8)
  - Subscribes: /cmd_vel         (geometry_msgs/msg/Twist) -> encodes $VEL frame to MCU

Supports two execution modes:
1. Standard ROS 2 + PySerial Mode:
   python3 src/serial_bridge_node.py --ros-args --params-file config/robot_params.yaml
2. Standalone Self-Test Mode (zero ROS 2 / hardware dependency):
   python3 src/serial_bridge_node.py --self-test
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import sys
from typing import Optional, Tuple


@dataclass
class SensTelemetry:
    """Validated sensor frame decoded from MCU $SENS UART line."""

    distance_m: float  # -1.0 when the ultrasonic reading is invalid (no echo)
    ir_mask: int

    @property
    def range_valid(self) -> bool:
        return self.distance_m >= 0.0


def compute_xor_checksum(payload: str) -> int:
    """Compute byte-wise XOR checksum matching firmware/sensor_serial_bridge.ino."""
    crc = 0
    for ch in payload.encode("ascii", errors="ignore"):
        crc ^= ch
    return crc & 0xFF


def parse_sens_frame(line: str) -> Optional[SensTelemetry]:
    """
    Validate and decode a single $SENS telemetry frame:
      $SENS,<dist_cm>,<ir_4bit_mask>,<hex_checksum>
    Returns SensTelemetry on valid checksum & bounds, or None on corruption.
    """
    raw = line.strip()
    if not raw.startswith("$SENS,") or raw.count(",") != 3:
        return None
    payload, recv_hex = raw[1:].rsplit(",", 1)
    if len(recv_hex) != 2:
        return None
    try:
        expected_crc = int(recv_hex, 16)
    except ValueError:
        return None
    if compute_xor_checksum(payload) != expected_crc:
        return None

    parts = payload.split(",")
    if len(parts) != 3 or parts[0] != "SENS":
        return None
    dist_str, mask_str = parts[1], parts[2]
    if len(mask_str) != 4 or any(c not in "01" for c in mask_str):
        return None
    try:
        dist_cm = float(dist_str)
    except ValueError:
        return None
    # -1.0 is the firmware's explicit "no echo / invalid" marker; anything
    # else outside [0, 500] cm is corruption and rejected.
    if dist_cm != -1.0 and (dist_cm < 0.0 or dist_cm > 500.0):
        return None

    distance_m = -1.0 if dist_cm == -1.0 else round(dist_cm / 100.0, 4)
    return SensTelemetry(distance_m=distance_m, ir_mask=int(mask_str, 2))


def encode_vel_frame(linear_x_mps: float, angular_z_radps: float) -> str:
    """
    Encode host /cmd_vel Twist into a checksummed $VEL command frame for the MCU:
      $VEL,<linear_x_mps:.3f>,<angular_z_radps:.3f>,<hex_checksum>\n
    Non-finite values (NaN / +inf / -inf) fail safe to zero velocity.
    """
    try:
        lin_raw = float(linear_x_mps)
        ang_raw = float(angular_z_radps)
    except (TypeError, ValueError):
        lin_raw, ang_raw = 0.0, 0.0
    if not (math.isfinite(lin_raw) and math.isfinite(ang_raw)):
        lin, ang = 0.0, 0.0
    else:
        lin = max(-1.0, min(1.0, lin_raw))
        ang = max(-3.0, min(3.0, ang_raw))
    payload = f"VEL,{lin:.3f},{ang:.3f}"
    crc = compute_xor_checksum(payload)
    return f"${payload},{crc:02X}\n"


def make_sens_frame(dist_cm: float, ir_mask_str: str) -> str:
    """Helper to generate a valid checksummed $SENS frame for testing."""
    payload = f"SENS,{dist_cm:.1f},{ir_mask_str}"
    crc = compute_xor_checksum(payload)
    return f"${payload},{crc:02X}\n"


def run_self_test() -> int:
    """Execute 7 deterministic UART protocol & checksum verification scenarios."""
    print("[SERIAL SELF-TEST] Running 7 UART protocol verification scenarios...")

    # Case 1: Valid nominal frame
    f1 = make_sens_frame(36.4, "0110")
    t1 = parse_sens_frame(f1)
    assert t1 is not None and abs(t1.distance_m - 0.364) < 1e-4 and t1.ir_mask == 0b0110
    print(f"  [PASS] Case 1 (Valid $SENS Frame)         -> dist = {t1.distance_m:.3f} m, ir_mask = 0b{t1.ir_mask:04b}")

    # Case 2: Corrupted XOR checksum (EMI bit flip) must be silently rejected
    f2_bad = "$SENS,36.4,0110,FF\n"
    t2 = parse_sens_frame(f2_bad)
    assert t2 is None
    print("  [PASS] Case 2 (Corrupted XOR Checksum)    -> rejected safely (None)")

    # Case 3: Truncated / malformed framing must be rejected
    t3 = parse_sens_frame("$SENS,24.8,01")
    assert t3 is None
    print("  [PASS] Case 3 (Truncated UART Frame)      -> rejected safely (None)")

    # Case 4: Out-of-range distance spike (999.9 cm) rejected
    f4_bad = make_sens_frame(999.9, "0110")
    t4 = parse_sens_frame(f4_bad)
    assert t4 is None
    print("  [PASS] Case 4 (Out-of-Bounds Spike)       -> rejected safely (None)")

    # Case 5: Firmware invalid-range marker (-1.0 cm) parses as invalid, not 4 m
    t5 = parse_sens_frame(make_sens_frame(-1.0, "0110"))
    assert t5 is not None and not t5.range_valid and t5.distance_m == -1.0
    print("  [PASS] Case 5 (Invalid Range Marker)      -> range_valid = False")

    # Case 6: Encode $VEL command frame and verify XOR integrity
    vel_frame = encode_vel_frame(0.250, -0.450)
    payload_v, hex_v = vel_frame.strip()[1:].rsplit(",", 1)
    assert compute_xor_checksum(payload_v) == int(hex_v, 16)
    print(f"  [PASS] Case 6 ($VEL Command Encode)       -> {vel_frame.strip()}")

    # Case 7: Non-finite /cmd_vel (NaN / Inf) must fail safe to zero velocity
    for bad_lin, bad_ang in [(float("nan"), 0.0), (float("inf"), -0.5), (0.2, float("-inf"))]:
        bad_frame = encode_vel_frame(bad_lin, bad_ang)
        assert bad_frame.startswith("$VEL,0.000,0.000,"), bad_frame
    print("  [PASS] Case 7 (NaN/Inf $VEL Fail-Safe)    -> $VEL,0.000,0.000,*")

    print("[SERIAL SELF-TEST] All 7/7 UART protocol scenarios passed successfully.")
    return 0


def run_ros2_serial_bridge() -> None:
    """Run live ROS 2 UART bridge node talking to the self-designed carrier board."""
    try:
        import serial
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import Range
        from std_msgs.msg import UInt8
    except ImportError as exc:
        sys.stderr.write(
            "[ERROR] Live serial bridge requires ROS 2 (rclpy) and pyserial.\n"
            "  -> Tip: Run 'python3 src/serial_bridge_node.py --self-test' for offline verification.\n"
        )
        raise SystemExit(1) from exc

    class SerialBridgeRosNode(Node):
        def __init__(self) -> None:
            super().__init__("serial_bridge_node")
            self.declare_parameter("serial_port", "/dev/ttyUSB0")
            self.declare_parameter("baudrate", 115200)
            port = str(self.get_parameter("serial_port").value)
            baud = int(self.get_parameter("baudrate").value)

            self.ser = serial.Serial(port, baud, timeout=0.05)
            self._rx_buf = b""
            self.range_pub = self.create_publisher(Range, "/ultrasonic/range", 10)
            self.ir_pub = self.create_publisher(UInt8, "/ir/line_mask", 10)
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
            self.create_timer(0.02, self._poll_serial)
            self.get_logger().info(f"serial_bridge_node connected to {port} @ {baud} bps.")

        def _poll_serial(self) -> None:
            # readline() can return a partial frame on timeout; buffer bytes
            # and only parse complete newline-terminated lines.
            if self.ser.in_waiting > 0:
                self._rx_buf += self.ser.read(self.ser.in_waiting)
            if len(self._rx_buf) > 4096:
                # No newline in 4 KiB: line noise / wrong baud. Drop the
                # buffer instead of growing it without bound.
                self._rx_buf = b""
            while b"\n" in self._rx_buf:
                raw_bytes, self._rx_buf = self._rx_buf.split(b"\n", 1)
                raw_line = raw_bytes.decode("ascii", errors="ignore")
                telem = parse_sens_frame(raw_line)
                if telem is None:
                    continue
                r_msg = Range()
                r_msg.header.stamp = self.get_clock().now().to_msg()
                r_msg.header.frame_id = "ultrasonic_link"
                r_msg.radiation_type = Range.ULTRASOUND
                r_msg.field_of_view = 0.26  # ~15 deg HC-SR04 beam cone
                r_msg.min_range = 0.02
                r_msg.max_range = 4.00
                # Invalid (no echo) is published as NaN (sensor fault /
                # unknown), never as a fake 4 m and not as +inf, which in
                # ROS convention means "no obstacle within range". All
                # in-repo consumers guard with math.isfinite().
                r_msg.range = float(telem.distance_m) if telem.range_valid else float("nan")
                self.range_pub.publish(r_msg)

                ir_msg = UInt8()
                ir_msg.data = int(telem.ir_mask) & 0x0F
                self.ir_pub.publish(ir_msg)

        def _on_cmd_vel(self, msg: Twist) -> None:
            frame = encode_vel_frame(msg.linear.x, msg.angular.z)
            self.ser.write(frame.encode("ascii"))

        def destroy_node(self) -> None:
            if self.ser.is_open:
                self.ser.close()
            super().destroy_node()

    rclpy.init()
    node = SerialBridgeRosNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(
        description="ROS 2 UART Serial Bridge Node ($SENS XOR Parser & $VEL Encoder)"
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run standalone UART protocol verification without ROS 2 or hardware",
    )
    args, _ = parser.parse_known_args()
    if args.self_test:
        return run_self_test()
    run_ros2_serial_bridge()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
