#!/usr/bin/env python3
"""Virtual MCU for the Qt ground station: no car required.

Emits $SENS telemetry at 20 Hz (a simulated obstacle approaching and
retreating, IR mask sweeping) and prints every $VEL command it receives,
verifying the XOR checksum the same way the firmware does.

Usage with a virtual serial pair (Linux):
    socat -d -d pty,raw,echo=0,link=/tmp/vcar0 pty,raw,echo=0,link=/tmp/vcar1
    python3 tools/fake_mcu.py /tmp/vcar0        # fake MCU side
    ./build/smartcar_gcs                        # connect to /tmp/vcar1 @115200

Or write straight to stdout to eyeball the frames:
    python3 tools/fake_mcu.py --stdout --seconds 2
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time


def xor_checksum(payload: str) -> int:
    crc = 0
    for ch in payload.encode("ascii"):
        crc ^= ch
    return crc & 0xFF


def make_sens_frame(dist_cm: float, ir_mask: int) -> bytes:
    payload = f"SENS,{dist_cm:.1f},{ir_mask:04b}"
    return f"${payload},{xor_checksum(payload):02X}\n".encode("ascii")


def parse_vel_frame(line: bytes) -> tuple[float, float] | None:
    raw = line.strip().decode("ascii", errors="ignore")
    if not raw.startswith("$VEL,") or raw.count(",") != 3:
        return None
    payload, recv_hex = raw[1:].rsplit(",", 1)
    try:
        if xor_checksum(payload) != int(recv_hex, 16):
            return None
        _, lin, ang = payload.split(",")
        return float(lin), float(ang)
    except ValueError:
        return None


def simulated_sample(t: float) -> tuple[float, int]:
    """Obstacle sine-sweeps 30..150 cm; every ~7 s a 0.5 s invalid burst."""
    if (t % 7.0) > 6.5:
        return -1.0, 0b0110
    dist_cm = 90.0 + 60.0 * math.sin(t * 0.8)
    # Line drifts left/right under the 4 IR sensors.
    phase = int((math.sin(t * 0.5) + 1.0) * 1.99)
    masks = [0b1000, 0b1100, 0b0110, 0b0011]
    return dist_cm, masks[phase]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="serial device, e.g. /tmp/vcar0")
    parser.add_argument("--stdout", action="store_true", help="write frames to stdout")
    parser.add_argument("--seconds", type=float, default=0.0,
                        help="stop after N seconds (0 = run until Ctrl-C)")
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()

    if not args.stdout and not args.port:
        parser.error("give a serial port or --stdout")

    fd = None
    if args.port:
        # Plain os.open + termios-free raw mode is enough for a pty pair;
        # for a real USB-serial device use pyserial if available.
        try:
            import serial  # type: ignore

            ser = serial.Serial(args.port, args.baud, timeout=0)
            write = ser.write
            read = lambda: ser.read(256)  # noqa: E731
        except ImportError:
            fd = os.open(args.port, os.O_RDWR | os.O_NONBLOCK)
            write = lambda data: os.write(fd, data)  # noqa: E731

            def read() -> bytes:
                try:
                    return os.read(fd, 256)
                except BlockingIOError:
                    return b""
    else:
        write = lambda data: sys.stdout.buffer.write(data) or sys.stdout.buffer.flush()  # noqa: E731
        read = lambda: b""  # noqa: E731

    start = time.monotonic()
    rx_buffer = b""
    try:
        while True:
            t = time.monotonic() - start
            if args.seconds and t >= args.seconds:
                break
            dist_cm, ir_mask = simulated_sample(t)
            write(make_sens_frame(dist_cm, ir_mask))

            chunk = read()
            if chunk:
                rx_buffer += chunk
                while b"\n" in rx_buffer:
                    line, rx_buffer = rx_buffer.split(b"\n", 1)
                    vel = parse_vel_frame(line)
                    if vel is not None:
                        print(f"[fake_mcu] $VEL lin={vel[0]:.3f} ang={vel[1]:.3f}",
                              file=sys.stderr)
            time.sleep(0.05)  # 20 Hz, matching the firmware
    except KeyboardInterrupt:
        pass
    finally:
        if fd is not None:
            os.close(fd)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
