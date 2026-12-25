"""Pure-Python CAN 2.0A codec matching firmware/stm32f4_freertos_can/core/can_protocol.c
and firmware/stm32f4_freertos_can/dbc/smartcar_v2.dbc byte-for-byte.
"""

from __future__ import annotations

from dataclasses import dataclass
import struct
from typing import Optional

CAN_ID_CMD_VEL = 0x101
CAN_ID_SENS_TELEMETRY = 0x201
CAN_ID_WHEEL_ODOM = 0x202
CAN_ID_DIAG_HEARTBEAT = 0x301
CAN_DLC = 8

CMD_FLAG_ESTOP_CLEAR = 1 << 0
CMD_FLAG_ENABLE = 1 << 1

FAULT_ESTOP_LATCHED = 1 << 0
FAULT_WATCHDOG = 1 << 1
FAULT_UNDERVOLTAGE = 1 << 2
FAULT_SENSOR_FAULT = 1 << 3
FAULT_CAN_ALIVE = 1 << 4
FAULT_SENSOR_STOP = 1 << 5

LINEAR_MIN_MMPS = -1000
LINEAR_MAX_MMPS = 1000
ANGULAR_MIN_MRADPS = -3000
ANGULAR_MAX_MRADPS = 3000

FSM_INIT = 0
FSM_READY = 1
FSM_CREEP = 2
FSM_ESTOP = 3
FSM_UNDERVOLTAGE = 4
FSM_WATCHDOG = 5
FSM_SENSOR_STOP = 6


def crc8_sae_j1850(data: bytes) -> int:
    """CRC-8/SAE-J1850 (poly=0x1D, init=0xFF, xorout=0xFF, no reflect)."""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x1D) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc ^ 0xFF


def _clamp_i16(val: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, int(val)))


class AliveCounterTracker:
    """Checks modulo-16 rolling counter (allows delta 1 or 2 for single-frame loss)."""

    def __init__(self) -> None:
        self.initialized = False
        self.last_counter = 0

    def reset(self) -> None:
        self.initialized = False
        self.last_counter = 0

    def check(self, counter: int) -> bool:
        c = counter & 0x0F
        if not self.initialized:
            self.initialized = True
            self.last_counter = c
            return True
        delta = (c - self.last_counter) & 0x0F
        self.last_counter = c
        return delta in (1, 2)


@dataclass(frozen=True)
class CmdVel:
    linear_mmps: int
    angular_mradps: int
    flags: int = CMD_FLAG_ENABLE
    reserved: int = 0
    alive_counter: int = 0


@dataclass(frozen=True)
class SensTelemetry:
    dist_mm: int
    ir_mask: int
    fault_flags: int
    vbat_mv: int
    alive_counter: int


@dataclass(frozen=True)
class WheelOdom:
    left_mmps: int
    right_mmps: int
    pwm_l_permille: int
    pwm_r_permille: int


@dataclass(frozen=True)
class DiagHeartbeat:
    fsm_state: int
    can_tec: int
    can_rec: int
    min_stack_words: int
    free_heap_kb: int
    uptime_s: int


def pack_cmd_vel(cmd: CmdVel) -> bytes:
    lin = _clamp_i16(cmd.linear_mmps, LINEAR_MIN_MMPS, LINEAR_MAX_MMPS)
    ang = _clamp_i16(cmd.angular_mradps, ANGULAR_MIN_MRADPS, ANGULAR_MAX_MRADPS)
    payload = struct.pack(
        "<hhBBB",
        lin,
        ang,
        cmd.flags & 0xFF,
        cmd.reserved & 0xFF,
        cmd.alive_counter & 0x0F,
    )
    return payload + bytes([crc8_sae_j1850(payload)])


def unpack_cmd_vel(data: bytes, tracker: Optional[AliveCounterTracker] = None) -> CmdVel:
    if len(data) != CAN_DLC:
        raise ValueError(f"invalid DLC {len(data)}, expected {CAN_DLC}")
    if data[7] != crc8_sae_j1850(data[:7]):
        raise ValueError("CRC-8 mismatch on CMD_VEL")
    lin, ang, flags, reserved, alive = struct.unpack("<hhBBB", data[:7])
    alive &= 0x0F
    if tracker is not None and not tracker.check(alive):
        raise ValueError(f"alive counter fault: {alive}")
    return CmdVel(
        linear_mmps=_clamp_i16(lin, LINEAR_MIN_MMPS, LINEAR_MAX_MMPS),
        angular_mradps=_clamp_i16(ang, ANGULAR_MIN_MRADPS, ANGULAR_MAX_MRADPS),
        flags=flags,
        reserved=reserved,
        alive_counter=alive,
    )


def pack_sens_telemetry(sens: SensTelemetry) -> bytes:
    payload = struct.pack(
        "<hBBHB",
        int(sens.dist_mm),
        sens.ir_mask & 0x0F,
        sens.fault_flags & 0xFF,
        sens.vbat_mv & 0xFFFF,
        sens.alive_counter & 0x0F,
    )
    return payload + bytes([crc8_sae_j1850(payload)])


def unpack_sens_telemetry(
    data: bytes, tracker: Optional[AliveCounterTracker] = None
) -> SensTelemetry:
    if len(data) != CAN_DLC:
        raise ValueError(f"invalid DLC {len(data)}, expected {CAN_DLC}")
    if data[7] != crc8_sae_j1850(data[:7]):
        raise ValueError("CRC-8 mismatch on SENS_TELEMETRY")
    dist_mm, ir_mask, fault_flags, vbat_mv, alive = struct.unpack("<hBBHB", data[:7])
    alive &= 0x0F
    if tracker is not None and not tracker.check(alive):
        raise ValueError(f"alive counter fault: {alive}")
    return SensTelemetry(
        dist_mm=dist_mm,
        ir_mask=ir_mask & 0x0F,
        fault_flags=fault_flags,
        vbat_mv=vbat_mv,
        alive_counter=alive,
    )


def pack_wheel_odom(odom: WheelOdom) -> bytes:
    return struct.pack(
        "<hhhh",
        int(odom.left_mmps),
        int(odom.right_mmps),
        int(odom.pwm_l_permille),
        int(odom.pwm_r_permille),
    )


def unpack_wheel_odom(data: bytes) -> WheelOdom:
    if len(data) != CAN_DLC:
        raise ValueError(f"invalid DLC {len(data)}, expected {CAN_DLC}")
    l_mmps, r_mmps, pwm_l, pwm_r = struct.unpack("<hhhh", data)
    return WheelOdom(l_mmps, r_mmps, pwm_l, pwm_r)


def pack_diag_heartbeat(diag: DiagHeartbeat) -> bytes:
    return struct.pack(
        "<BBBBHH",
        diag.fsm_state & 0xFF,
        diag.can_tec & 0xFF,
        diag.can_rec & 0xFF,
        diag.min_stack_words & 0xFF,
        diag.free_heap_kb & 0xFFFF,
        diag.uptime_s & 0xFFFF,
    )


def unpack_diag_heartbeat(data: bytes) -> DiagHeartbeat:
    if len(data) != CAN_DLC:
        raise ValueError(f"invalid DLC {len(data)}, expected {CAN_DLC}")
    fsm_state, tec, rec, stack_w, heap_kb, uptime_s = struct.unpack("<BBBBHH", data)
    return DiagHeartbeat(fsm_state, tec, rec, stack_w, heap_kb, uptime_s)
