from __future__ import annotations

import time
import can

from tests.hil_protocol.can_codec import (
    CAN_ID_CMD_VEL,
    CAN_ID_DIAG_HEARTBEAT,
    CAN_ID_SENS_TELEMETRY,
    CAN_ID_WHEEL_ODOM,
    CMD_FLAG_ENABLE,
    CMD_FLAG_ESTOP_CLEAR,
    CmdVel,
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
    pack_cmd_vel,
    unpack_diag_heartbeat,
    unpack_sens_telemetry,
    unpack_wheel_odom,
)


def _send_cmd(
    bus: can.Bus,
    lin_mmps: int,
    ang_mradps: int,
    alive: int,
    flags: int = CMD_FLAG_ENABLE,
) -> None:
    msg = can.Message(
        arbitration_id=CAN_ID_CMD_VEL,
        data=pack_cmd_vel(
            CmdVel(
                linear_mmps=lin_mmps,
                angular_mradps=ang_mradps,
                flags=flags,
                alive_counter=alive & 0x0F,
            )
        ),
        is_extended_id=False,
    )
    bus.send(msg)


def _drain_rx(bus: can.Bus) -> None:
    while bus.recv(timeout=0.0) is not None:
        pass


def _wait_for(bus: can.Bus, arb_id: int, timeout_s: float = 0.5) -> can.Message:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = bus.recv(timeout=0.05)
        if msg is not None and msg.arbitration_id == arb_id:
            return msg
    raise AssertionError(f"Timed out waiting for CAN ID 0x{arb_id:03X}")


def _wait_condition(predicate, timeout_s: float = 1.2, step_s: float = 0.01) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(step_s)
    raise AssertionError("Timed out waiting for ECU condition")


def _drive_until(
    tester: can.Bus,
    lin_mmps: int,
    ang_mradps: int,
    alive: int,
    predicate,
    *,
    flags: int = CMD_FLAG_ENABLE,
    timeout_s: float = 1.5,
    step_s: float = 0.02,
) -> int:
    """Continuously send CMD_VEL keepalives until predicate() becomes True."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        _send_cmd(tester, lin_mmps, ang_mradps, alive, flags=flags)
        alive += 1
        if predicate():
            return alive
        time.sleep(step_s)
    raise AssertionError("Timed out waiting for ECU state transition while driving CMD_VEL")


def test_telemetry_cadence_and_heartbeat(virtual_can_rig) -> None:
    _ecu, tester = virtual_can_rig
    sens_times = []
    hb_seen = False
    deadline = time.monotonic() + 0.65
    while time.monotonic() < deadline:
        msg = tester.recv(timeout=0.05)
        if msg is None:
            continue
        if msg.arbitration_id == CAN_ID_SENS_TELEMETRY:
            unpack_sens_telemetry(bytes(msg.data))
            sens_times.append(time.monotonic())
        elif msg.arbitration_id == CAN_ID_DIAG_HEARTBEAT:
            unpack_diag_heartbeat(bytes(msg.data))
            hb_seen = True
    assert len(sens_times) >= 22, f"expected >=22 telemetry frames in 0.65s (~50 Hz nominal), got {len(sens_times)}"
    assert hb_seen, "expected DIAG_HEARTBEAT (0x301) at 2 Hz"


def test_cmd_vel_drives_odom_and_watchdog_stops(virtual_can_rig) -> None:
    ecu, tester = virtual_can_rig
    alive = _drive_until(
        tester, 250, 0, 0, lambda: ecu.fsm_state == FSM_READY and ecu._cmd_lin_mmps == 250.0
    )

    _drain_rx(tester)
    odom = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    assert odom.left_mmps > 200 and odom.right_mmps > 200
    assert ecu.fsm_state == FSM_READY

    # Stop sending CMD_VEL -> wait past 500 ms watchdog, then inspect fresh frame
    _wait_condition(lambda: ecu.fsm_state == FSM_WATCHDOG and (ecu.fault_flags & FAULT_WATCHDOG) != 0, timeout_s=1.2)
    _drain_rx(tester)
    odom_after = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    sens_after = unpack_sens_telemetry(bytes(_wait_for(tester, CAN_ID_SENS_TELEMETRY).data))
    assert odom_after.left_mmps == 0 and odom_after.right_mmps == 0
    assert (sens_after.fault_flags & FAULT_WATCHDOG) != 0
    assert ecu.fsm_state == FSM_WATCHDOG
    assert alive > 0


def test_estop_latch_reverse_allowed_and_hysteresis_clear(virtual_can_rig) -> None:
    ecu, tester = virtual_can_rig
    ecu.set_distance_mm(150)  # <= 180 mm triggers latched e-stop
    alive = _drive_until(
        tester, 250, 0, 0, lambda: ecu.fsm_state == FSM_ESTOP and (ecu.fault_flags & FAULT_ESTOP_LATCHED) != 0
    )

    _drain_rx(tester)
    odom = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    sens = unpack_sens_telemetry(bytes(_wait_for(tester, CAN_ID_SENS_TELEMETRY).data))
    assert ecu.fsm_state == FSM_ESTOP
    assert (sens.fault_flags & FAULT_ESTOP_LATCHED) != 0
    assert odom.left_mmps == 0 and odom.right_mmps == 0

    # Reverse must still be allowed during e-stop
    alive = _drive_until(
        tester, -180, 0, alive, lambda: ecu.fsm_state == FSM_ESTOP and ecu._cmd_lin_mmps == -180.0
    )
    _drain_rx(tester)
    odom_rev = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    assert odom_rev.left_mmps < -150 and odom_rev.right_mmps < -150

    # Clear distance >= 220 mm for >= 3 telemetry cycles -> FSM returns READY
    ecu.set_distance_mm(350)
    alive = _drive_until(
        tester, 220, 0, alive, lambda: ecu.fsm_state == FSM_READY and ecu._cmd_lin_mmps == 220.0
    )
    _drain_rx(tester)
    odom_clr = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    assert ecu.fsm_state == FSM_READY
    assert odom_clr.left_mmps > 180


def test_undervoltage_latch_and_invalid_sensor_degradation(virtual_can_rig) -> None:
    ecu, tester = virtual_can_rig
    ecu.set_vbat_mv(6400)
    alive = _drive_until(
        tester, 250, 0, 0, lambda: ecu.fsm_state == FSM_UNDERVOLTAGE and (ecu.fault_flags & FAULT_UNDERVOLTAGE) != 0
    )
    _drain_rx(tester)
    sens_uv = unpack_sens_telemetry(bytes(_wait_for(tester, CAN_ID_SENS_TELEMETRY).data))
    assert (sens_uv.fault_flags & FAULT_UNDERVOLTAGE) != 0
    assert ecu.fsm_state == FSM_UNDERVOLTAGE

    # Recover voltage for >= 5 samples
    ecu.set_vbat_mv(7400)
    alive = _drive_until(tester, 250, 0, alive, lambda: ecu.fsm_state == FSM_READY)
    assert ecu.fsm_state == FSM_READY

    # Invalid ultrasonic (-1 mm) streak >= 3 triggers symmetric creep clamp (|lin| <= 80 mm/s, ang = 0)
    ecu.set_distance_mm(-1)
    alive = _drive_until(
        tester,
        250,
        1200,
        alive,
        lambda: ecu.fsm_state == FSM_CREEP and ecu._invalid_streak >= 3 and ecu._cmd_lin_mmps == 250.0,
    )
    _drain_rx(tester)
    odom_creep = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    sens_creep = unpack_sens_telemetry(bytes(_wait_for(tester, CAN_ID_SENS_TELEMETRY).data))
    assert ecu.fsm_state == FSM_CREEP
    assert (sens_creep.fault_flags & FAULT_SENSOR_FAULT) != 0
    assert (sens_creep.fault_flags & FAULT_SENSOR_STOP) == 0
    assert 0 <= odom_creep.left_mmps <= 80
    assert odom_creep.left_mmps == odom_creep.right_mmps

    # Reverse + angular during invalid streak >= 3 must be symmetrically clamped (not full-speed reverse)
    alive = _drive_until(
        tester,
        -400,
        -1500,
        alive,
        lambda: ecu.fsm_state == FSM_CREEP and ecu._cmd_lin_mmps == -400.0 and ecu._cmd_ang_mradps == -1500.0,
    )
    _drain_rx(tester)
    odom_rev_creep = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    assert ecu.fsm_state == FSM_CREEP
    assert -80 <= odom_rev_creep.left_mmps <= 0
    assert odom_rev_creep.left_mmps == odom_rev_creep.right_mmps

    # Persistent invalid streak >= 20 enters FSM_SENSOR_STOP and forces ALL outputs to zero
    alive = _drive_until(
        tester,
        -400,
        1500,
        alive,
        lambda: ecu.fsm_state == FSM_SENSOR_STOP and ecu._invalid_streak >= 20,
        timeout_s=2.0,
    )
    _drain_rx(tester)
    odom_stop = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    sens_stop = unpack_sens_telemetry(bytes(_wait_for(tester, CAN_ID_SENS_TELEMETRY).data))
    assert ecu.fsm_state == FSM_SENSOR_STOP
    assert (sens_stop.fault_flags & (FAULT_SENSOR_FAULT | FAULT_SENSOR_STOP)) == (
        FAULT_SENSOR_FAULT | FAULT_SENSOR_STOP
    )
    assert odom_stop.left_mmps == 0 and odom_stop.right_mmps == 0


def test_estop_with_invalid_sensor_degrades_and_stops(virtual_can_rig) -> None:
    """P1 regression: ESTOP latched must NOT bypass >=3 creep clamp or >=20 full stop."""
    ecu, tester = virtual_can_rig

    # 1) Latch ESTOP with close obstacle (<= 180 mm)
    ecu.set_distance_mm(150)
    alive = _drive_until(tester, 250, 0, 0, lambda: ecu.fsm_state == FSM_ESTOP)
    assert ecu.fsm_state == FSM_ESTOP

    # 2) Inject >= 3 invalid ultrasonic frames while ESTOP remains latched:
    #    reverse + angular must be clamped to -80 mm/s with ang = 0 (equal wheel speeds)
    ecu.set_distance_mm(-1)
    alive = _drive_until(
        tester,
        -400,
        1500,
        alive,
        lambda: ecu.fsm_state == FSM_ESTOP
        and ecu._invalid_streak >= 3
        and (ecu.fault_flags & (FAULT_ESTOP_LATCHED | FAULT_SENSOR_FAULT)) == (FAULT_ESTOP_LATCHED | FAULT_SENSOR_FAULT)
        and ecu._cmd_lin_mmps == -400.0,
    )
    _drain_rx(tester)
    odom_deg = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    sens_deg = unpack_sens_telemetry(bytes(_wait_for(tester, CAN_ID_SENS_TELEMETRY).data))
    assert ecu.fsm_state == FSM_ESTOP
    assert (sens_deg.fault_flags & (FAULT_ESTOP_LATCHED | FAULT_SENSOR_FAULT)) == (
        FAULT_ESTOP_LATCHED | FAULT_SENSOR_FAULT
    )
    assert -80 <= odom_deg.left_mmps < 0
    assert odom_deg.left_mmps == odom_deg.right_mmps

    # 3) Continue to >= 20 invalid frames while ESTOP is still latched:
    #    must transition to FSM_SENSOR_STOP and force BOTH wheels to 0 even on reverse + angular
    alive = _drive_until(
        tester,
        -400,
        1500,
        alive,
        lambda: ecu.fsm_state == FSM_SENSOR_STOP and ecu._invalid_streak >= 20,
        timeout_s=2.0,
    )
    _drain_rx(tester)
    odom_stop = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    sens_stop = unpack_sens_telemetry(bytes(_wait_for(tester, CAN_ID_SENS_TELEMETRY).data))
    assert ecu.fsm_state == FSM_SENSOR_STOP
    assert (sens_stop.fault_flags & (FAULT_ESTOP_LATCHED | FAULT_SENSOR_FAULT | FAULT_SENSOR_STOP)) == (
        FAULT_ESTOP_LATCHED | FAULT_SENSOR_FAULT | FAULT_SENSOR_STOP
    )
    assert odom_stop.left_mmps == 0 and odom_stop.right_mmps == 0


def test_alive_fault_stops_and_cmd_flags_enforced(virtual_can_rig) -> None:
    ecu, tester = virtual_can_rig
    alive = _drive_until(tester, 250, 0, 0, lambda: ecu.fsm_state == FSM_READY)
    assert ecu.fsm_state == FSM_READY

    # Frozen alive counter -> FAULT_CAN_ALIVE and immediate motor stop
    frozen = (alive - 1) & 0x0F
    _send_cmd(tester, 250, 0, frozen)
    _wait_condition(
        lambda: ecu.fsm_state == FSM_WATCHDOG and (ecu.fault_flags & FAULT_CAN_ALIVE) != 0,
        timeout_s=0.6,
    )
    _drain_rx(tester)
    odom_fault = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    sens_fault = unpack_sens_telemetry(bytes(_wait_for(tester, CAN_ID_SENS_TELEMETRY).data))
    assert (sens_fault.fault_flags & FAULT_CAN_ALIVE) != 0
    assert ecu.fsm_state == FSM_WATCHDOG
    assert odom_fault.left_mmps == 0 and odom_fault.right_mmps == 0

    # Advancing alive counter with CMD_FLAG_ENABLE=0 keeps READY but holds zero speed
    alive = _drive_until(
        tester,
        300,
        500,
        alive,
        lambda: ecu.fsm_state == FSM_READY and not ecu._cmd_enabled,
        flags=0,
    )
    _drain_rx(tester)
    odom_dis = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    assert ecu.fsm_state == FSM_READY
    assert odom_dis.left_mmps == 0 and odom_dis.right_mmps == 0

    # CMD_FLAG_ESTOP_CLEAR must NOT override active <= 180 mm obstacle
    ecu.set_distance_mm(140)
    alive = _drive_until(
        tester,
        250,
        0,
        alive,
        lambda: ecu.fsm_state == FSM_ESTOP,
        flags=CMD_FLAG_ENABLE | CMD_FLAG_ESTOP_CLEAR,
    )
    _drain_rx(tester)
    odom_blk = unpack_wheel_odom(bytes(_wait_for(tester, CAN_ID_WHEEL_ODOM).data))
    assert ecu.fsm_state == FSM_ESTOP
    assert odom_blk.left_mmps == 0 and odom_blk.right_mmps == 0


def test_corrupt_crc_frame_ignored_by_ecu(virtual_can_rig) -> None:
    ecu, tester = virtual_can_rig
    bad = bytearray(pack_cmd_vel(CmdVel(linear_mmps=400, angular_mradps=0, alive_counter=0)))
    bad[7] ^= 0xFF
    tester.send(can.Message(arbitration_id=CAN_ID_CMD_VEL, data=bytes(bad), is_extended_id=False))
    _wait_condition(lambda: ecu.rx_crc_errors >= 1 and ecu.fsm_state == FSM_WATCHDOG, timeout_s=0.6)
    assert ecu.rx_crc_errors >= 1
    assert ecu.fsm_state == FSM_WATCHDOG
