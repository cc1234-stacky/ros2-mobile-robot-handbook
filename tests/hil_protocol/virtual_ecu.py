"""Threaded Virtual STM32F407 ECU on python-can virtual bus for SIL testing.

Mirrors core/safety_fsm.c timing and safety interlocks:
  - 50 Hz nominal SENS_TELEMETRY (0x201) + WHEEL_ODOM (0x202)
    (dynamic recv timeout + absolute-schedule compensation; subject to host-OS non-RTOS
    timer granularity/jitter — ~48-50 Hz average measured on Windows/Linux, not STM32 RTOS hard real-time)
  - 2 Hz nominal DIAG_HEARTBEAT (0x301)
  - 500 ms CMD_VEL (0x101) watchdog + alive-counter fault stop
  - CMD flags: bit1=enable, bit0=estop_clear_req (safe-range gated)
  - <= 180 mm latched e-stop (3 consecutive >= 220 mm to clear; reverse allowed)
  - < 6600 mV undervoltage latch (5 consecutive >= 7000 mV to clear)
  - Invalid ultrasonic (-1 mm) streak: >= 3 symmetric |lin|<=80 mm/s & ang=0 (including ESTOP reverse), >= 20 full stop (FSM_SENSOR_STOP, overrides ESTOP)
"""

from __future__ import annotations

from collections import deque
import threading
import time

import can

from tests.hil_protocol.can_codec import (
    AliveCounterTracker,
    CAN_ID_CMD_VEL,
    CAN_ID_DIAG_HEARTBEAT,
    CAN_ID_SENS_TELEMETRY,
    CAN_ID_WHEEL_ODOM,
    CMD_FLAG_ENABLE,
    CMD_FLAG_ESTOP_CLEAR,
    DiagHeartbeat,
    FAULT_CAN_ALIVE,
    FAULT_ESTOP_LATCHED,
    FAULT_SENSOR_FAULT,
    FAULT_SENSOR_STOP,
    FAULT_UNDERVOLTAGE,
    FAULT_WATCHDOG,
    FSM_CREEP,
    FSM_ESTOP,
    FSM_READY,
    FSM_SENSOR_STOP,
    FSM_UNDERVOLTAGE,
    FSM_WATCHDOG,
    SensTelemetry,
    WheelOdom,
    pack_diag_heartbeat,
    pack_sens_telemetry,
    pack_wheel_odom,
    unpack_cmd_vel,
)

WHEEL_BASE_M = 0.145
MAX_WHEEL_MMPS = 450.0


class VirtualSmartCarECU:
    def __init__(
        self,
        channel: str,
        telemetry_hz: float = 50.0,
        diag_hz: float = 2.0,
        watchdog_s: float = 0.50,
    ) -> None:
        self.channel = channel
        self.telemetry_period = 1.0 / telemetry_hz
        self.diag_period = 1.0 / diag_hz
        self.watchdog_s = watchdog_s

        self._bus = can.Bus(interface="virtual", channel=channel, receive_own_messages=False)
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None

        # Plant / sensor inputs
        self._raw_dist_mm = 600
        self._ir_mask = 0b0110
        self._vbat_mv = 7400
        self._silence_tx = False

        # FSM state
        self._start_t = time.monotonic()
        self._median_buf: deque[int] = deque(maxlen=5)
        self._filtered_dist_mm = 600
        self._invalid_streak = 0
        self._estop_latched = False
        self._estop_clear_count = 0
        self._uv_latched = False
        self._uv_clear_count = 0
        self._sensor_fault = False
        self._can_alive_fault = False
        self._cmd_received = False
        self._cmd_enabled = False
        self._last_cmd_t = self._start_t
        self._cmd_lin_mmps = 0.0
        self._cmd_ang_mradps = 0.0
        self._alive_tracker = AliveCounterTracker()
        self._tx_alive = 0
        self.fsm_state = FSM_READY
        self.fault_flags = 0
        self.rx_crc_errors = 0

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop_evt.clear()
        self._start_t = time.monotonic()
        self._last_cmd_t = self._start_t
        self._thread = threading.Thread(target=self._run, name="VirtualECU", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._bus.shutdown()

    def set_distance_mm(self, dist_mm: int) -> None:
        with self._lock:
            self._raw_dist_mm = int(dist_mm)

    def set_vbat_mv(self, vbat_mv: int) -> None:
        with self._lock:
            self._vbat_mv = int(vbat_mv)

    def set_ir_mask(self, ir_mask: int) -> None:
        with self._lock:
            self._ir_mask = int(ir_mask) & 0x0F

    def inject_bus_silence(self, silent: bool) -> None:
        with self._lock:
            self._silence_tx = bool(silent)

    def _update_range_locked(self, raw_dist_mm: int) -> None:
        if raw_dist_mm < 0 or raw_dist_mm > 5000:
            self._invalid_streak = min(255, self._invalid_streak + 1)
            self._estop_clear_count = 0
            if self._invalid_streak >= 3:
                self._sensor_fault = True
            if self._invalid_streak >= 20:
                self._filtered_dist_mm = -1
            return

        self._invalid_streak = 0
        self._sensor_fault = False
        self._median_buf.append(raw_dist_mm)
        sorted_buf = sorted(self._median_buf)
        self._filtered_dist_mm = sorted_buf[len(sorted_buf) // 2]

        if raw_dist_mm <= 180 or self._filtered_dist_mm <= 180:
            self._estop_latched = True
            self._estop_clear_count = 0
        elif self._estop_latched:
            if raw_dist_mm >= 220:
                self._estop_clear_count += 1
                if self._estop_clear_count >= 3:
                    self._estop_latched = False
                    self._estop_clear_count = 0
            else:
                self._estop_clear_count = 0

    def _update_vbat_locked(self, vbat_mv: int) -> None:
        if vbat_mv < 6600:
            self._uv_latched = True
            self._uv_clear_count = 0
        elif self._uv_latched:
            if vbat_mv >= 7000:
                self._uv_clear_count += 1
                if self._uv_clear_count >= 5:
                    self._uv_latched = False
                    self._uv_clear_count = 0
            else:
                self._uv_clear_count = 0

    def _compute_outputs_locked(self, now: float) -> tuple[float, float]:
        wd_timeout = (not self._cmd_received) or ((now - self._last_cmd_t) > self.watchdog_s)
        flags = 0
        if self._estop_latched:
            flags |= FAULT_ESTOP_LATCHED
        if wd_timeout:
            flags |= FAULT_WATCHDOG
        if self._uv_latched:
            flags |= FAULT_UNDERVOLTAGE
        if self._sensor_fault:
            flags |= FAULT_SENSOR_FAULT
        if self._invalid_streak >= 20:
            flags |= FAULT_SENSOR_STOP
        if self._can_alive_fault:
            flags |= FAULT_CAN_ALIVE
        self.fault_flags = flags

        lin = 0.0
        ang = 0.0
        if self._uv_latched:
            self.fsm_state = FSM_UNDERVOLTAGE
        elif wd_timeout or self._can_alive_fault:
            self.fsm_state = FSM_WATCHDOG
        elif self._invalid_streak >= 20:
            self.fsm_state = FSM_SENSOR_STOP
            lin = 0.0
            ang = 0.0
        elif self._estop_latched:
            self.fsm_state = FSM_ESTOP
            if self._cmd_enabled and self._cmd_lin_mmps < 0.0:
                if self._invalid_streak >= 3:
                    lin = max(-80.0, self._cmd_lin_mmps)
                    ang = 0.0
                else:
                    lin = self._cmd_lin_mmps
                    ang = self._cmd_ang_mradps
        elif self._invalid_streak >= 3:
            self.fsm_state = FSM_CREEP
            if self._cmd_enabled:
                lin = max(-80.0, min(80.0, self._cmd_lin_mmps))
            else:
                lin = 0.0
            ang = 0.0
        else:
            self.fsm_state = FSM_READY
            if self._cmd_enabled:
                lin = self._cmd_lin_mmps
                ang = self._cmd_ang_mradps

        vl = lin - 0.5 * ang * WHEEL_BASE_M
        vr = lin + 0.5 * ang * WHEEL_BASE_M
        max_abs = max(abs(vl), abs(vr))
        if max_abs > MAX_WHEEL_MMPS:
            scale = MAX_WHEEL_MMPS / max_abs
            vl *= scale
            vr *= scale
        return vl, vr

    def _run(self) -> None:
        next_telem = time.monotonic()
        next_diag = next_telem

        while not self._stop_evt.is_set():
            now = time.monotonic()
            remaining = min(next_telem, next_diag) - now
            recv_timeout = 0.0 if remaining <= 0.0 else min(0.005, remaining)
            msg = self._bus.recv(timeout=recv_timeout)
            now = time.monotonic()
            if msg is not None and msg.arbitration_id == CAN_ID_CMD_VEL:
                try:
                    cmd = unpack_cmd_vel(bytes(msg.data), tracker=self._alive_tracker)
                except ValueError as exc:
                    with self._lock:
                        if "CRC-8" in str(exc):
                            self.rx_crc_errors += 1
                        elif "alive counter" in str(exc):
                            self._can_alive_fault = True
                else:
                    with self._lock:
                        self._can_alive_fault = False
                        self._cmd_enabled = bool(cmd.flags & CMD_FLAG_ENABLE)
                        if self._cmd_enabled:
                            self._cmd_lin_mmps = float(cmd.linear_mmps)
                            self._cmd_ang_mradps = float(cmd.angular_mradps)
                        else:
                            self._cmd_lin_mmps = 0.0
                            self._cmd_ang_mradps = 0.0
                        if (cmd.flags & CMD_FLAG_ESTOP_CLEAR) and self._estop_latched:
                            if (
                                self._invalid_streak == 0
                                and self._raw_dist_mm >= 220
                                and self._filtered_dist_mm >= 220
                            ):
                                self._estop_latched = False
                                self._estop_clear_count = 0
                        self._cmd_received = True
                        self._last_cmd_t = now

            if now >= next_telem:
                next_telem = max(next_telem + self.telemetry_period, now - self.telemetry_period)
                with self._lock:
                    self._update_range_locked(self._raw_dist_mm)
                    self._update_vbat_locked(self._vbat_mv)
                    vl, vr = self._compute_outputs_locked(now)
                    silent = self._silence_tx
                    sens = SensTelemetry(
                        dist_mm=self._raw_dist_mm if self._invalid_streak == 0 else -1,
                        ir_mask=self._ir_mask,
                        fault_flags=self.fault_flags,
                        vbat_mv=self._vbat_mv,
                        alive_counter=self._tx_alive,
                    )
                    self._tx_alive = (self._tx_alive + 1) & 0x0F
                    odom = WheelOdom(
                        left_mmps=int(round(vl)),
                        right_mmps=int(round(vr)),
                        pwm_l_permille=int(round((vl / MAX_WHEEL_MMPS) * 1000.0)),
                        pwm_r_permille=int(round((vr / MAX_WHEEL_MMPS) * 1000.0)),
                    )
                if not silent:
                    self._bus.send(
                        can.Message(
                            arbitration_id=CAN_ID_SENS_TELEMETRY,
                            data=pack_sens_telemetry(sens),
                            is_extended_id=False,
                        )
                    )
                    self._bus.send(
                        can.Message(
                            arbitration_id=CAN_ID_WHEEL_ODOM,
                            data=pack_wheel_odom(odom),
                            is_extended_id=False,
                        )
                    )

            if now >= next_diag:
                next_diag = max(next_diag + self.diag_period, now - self.diag_period)
                with self._lock:
                    silent = self._silence_tx
                    hb = DiagHeartbeat(
                        fsm_state=self.fsm_state,
                        can_tec=0,
                        can_rec=self.rx_crc_errors & 0xFF,
                        min_stack_words=96,
                        free_heap_kb=20,
                        uptime_s=int(now - self._start_t) & 0xFFFF,
                    )
                if not silent:
                    self._bus.send(
                        can.Message(
                            arbitration_id=CAN_ID_DIAG_HEARTBEAT,
                            data=pack_diag_heartbeat(hb),
                            is_extended_id=False,
                        )
                    )
