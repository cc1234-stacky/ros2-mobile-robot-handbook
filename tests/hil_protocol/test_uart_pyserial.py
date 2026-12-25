from __future__ import annotations

import math
import time

from src.serial_bridge_node import (
    compute_xor_checksum,
    encode_vel_frame,
    make_sens_frame,
    parse_sens_frame,
)


def _drain_frames(ser) -> list[str]:
    buf = b""
    deadline = time.monotonic() + 0.15
    while time.monotonic() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf += chunk
        elif buf.endswith(b"\n"):
            break
    return [line.decode("ascii", errors="ignore") for line in buf.splitlines() if line]


def test_uart_half_frame_and_glued_frames(uart_loopback) -> None:
    f1 = make_sens_frame(42.5, "0110").encode("ascii")
    f2 = make_sens_frame(18.0, "1111").encode("ascii")

    # Split f1 into two chunks and glue f2 immediately after
    uart_loopback.write(f1[:6])
    time.sleep(0.01)
    uart_loopback.write(f1[6:] + f2)
    lines = _drain_frames(uart_loopback)

    assert len(lines) == 2
    t1 = parse_sens_frame(lines[0])
    t2 = parse_sens_frame(lines[1])
    assert t1 is not None and abs(t1.distance_m - 0.425) < 1e-4 and t1.ir_mask == 0b0110
    assert t2 is not None and abs(t2.distance_m - 0.180) < 1e-4 and t2.ir_mask == 0b1111


def test_uart_garbage_prefix_and_corrupt_xor_rejected(uart_loopback) -> None:
    good = make_sens_frame(36.4, "0110")
    bad = "$SENS,36.4,0110,FF\n"
    noise = "NOISE_GARBAGE\n"
    uart_loopback.write((noise + bad + good).encode("ascii"))
    lines = _drain_frames(uart_loopback)

    parsed = [parse_sens_frame(ln) for ln in lines]
    valid = [p for p in parsed if p is not None]
    assert len(valid) == 1
    assert abs(valid[0].distance_m - 0.364) < 1e-4


def test_uart_vel_encode_nan_inf_and_loopback_latency(uart_loopback) -> None:
    for lin, ang in [(math.nan, 0.2), (math.inf, -0.3), (0.1, -math.inf)]:
        frame = encode_vel_frame(lin, ang)
        assert frame.startswith("$VEL,0.000,0.000,")

    latencies_ms = []
    for i in range(40):
        frame = encode_vel_frame(0.25, -0.45)
        payload, hex_crc = frame.strip()[1:].rsplit(",", 1)
        assert compute_xor_checksum(payload) == int(hex_crc, 16)
        t0 = time.perf_counter()
        uart_loopback.write(frame.encode("ascii"))
        echo = uart_loopback.readline()
        latencies_ms.append((time.perf_counter() - t0) * 1000.0)
        assert echo.decode("ascii") == frame, f"iteration {i}"

    latencies_ms.sort()
    p99 = latencies_ms[int(len(latencies_ms) * 0.99)]
    assert p99 < 50.0, f"UART loopback p99 latency too high: {p99:.2f} ms"
