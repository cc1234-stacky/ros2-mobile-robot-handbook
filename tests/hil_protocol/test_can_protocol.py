from __future__ import annotations

import pytest

from tests.hil_protocol.can_codec import (
    AliveCounterTracker,
    CAN_ID_CMD_VEL,
    CAN_ID_DIAG_HEARTBEAT,
    CAN_ID_SENS_TELEMETRY,
    CAN_ID_WHEEL_ODOM,
    CMD_FLAG_ENABLE,
    CmdVel,
    DiagHeartbeat,
    FAULT_ESTOP_LATCHED,
    FSM_READY,
    FSM_SENSOR_STOP,
    SensTelemetry,
    WheelOdom,
    crc8_sae_j1850,
    pack_cmd_vel,
    pack_diag_heartbeat,
    pack_sens_telemetry,
    pack_wheel_odom,
    unpack_cmd_vel,
    unpack_diag_heartbeat,
    unpack_sens_telemetry,
    unpack_wheel_odom,
)


def test_crc8_golden_vector() -> None:
    assert crc8_sae_j1850(b"123456789") == 0x4B


@pytest.mark.parametrize(
    "lin,ang,flags,alive",
    [
        (0, 0, 0, 0),
        (250, -450, CMD_FLAG_ENABLE, 3),
        (1000, 3000, CMD_FLAG_ENABLE, 15),
        (-1000, -3000, 0x03, 7),
    ],
)
def test_cmd_vel_codec_and_dbc_cross_check(smartcar_dbc, lin: int, ang: int, flags: int, alive: int) -> None:
    cmd = CmdVel(linear_mmps=lin, angular_mradps=ang, flags=flags, alive_counter=alive)
    raw = pack_cmd_vel(cmd)
    decoded = unpack_cmd_vel(raw)
    assert decoded == cmd

    # Cross-decode with cantools against smartcar_v2.dbc
    msg_def = smartcar_dbc.get_message_by_frame_id(CAN_ID_CMD_VEL)
    dbc_decoded = msg_def.decode(raw)
    assert dbc_decoded["linear_mmps"] == lin
    assert dbc_decoded["angular_mradps"] == ang
    assert dbc_decoded["flags"] == flags
    assert dbc_decoded["alive_counter"] == alive
    assert dbc_decoded["crc8"] == raw[7]


def test_cmd_vel_clamping_and_dlc_errors() -> None:
    raw = pack_cmd_vel(CmdVel(linear_mmps=5000, angular_mradps=-9000))
    dec = unpack_cmd_vel(raw)
    assert dec.linear_mmps == 1000
    assert dec.angular_mradps == -3000
    with pytest.raises(ValueError, match="DLC"):
        unpack_cmd_vel(raw[:7])


@pytest.mark.parametrize("byte_idx", range(8))
def test_cmd_vel_single_bit_flip_rejected(byte_idx: int) -> None:
    raw = bytearray(pack_cmd_vel(CmdVel(linear_mmps=300, angular_mradps=-600, alive_counter=5)))
    raw[byte_idx] ^= 0x08
    with pytest.raises(ValueError, match="CRC-8"):
        unpack_cmd_vel(bytes(raw))


def test_alive_counter_rules() -> None:
    tr = AliveCounterTracker()
    assert tr.check(0) is True
    assert tr.check(1) is True
    assert tr.check(3) is True   # 1 missed frame permitted
    assert tr.check(3) is False  # frozen counter fault
    assert tr.check(9) is False  # unexpected jump
    tr.reset()
    assert tr.check(15) is True
    assert tr.check(0) is True   # modulo-16 wrap OK


def test_sens_odom_diag_dbc_roundtrip(smartcar_dbc) -> None:
    sens = SensTelemetry(dist_mm=-1, ir_mask=0b1010, fault_flags=FAULT_ESTOP_LATCHED, vbat_mv=7420, alive_counter=9)
    raw_sens = pack_sens_telemetry(sens)
    assert unpack_sens_telemetry(raw_sens) == sens
    d_sens = smartcar_dbc.get_message_by_frame_id(CAN_ID_SENS_TELEMETRY).decode(raw_sens)
    assert d_sens["dist_mm"] == -1
    assert d_sens["vbat_mv"] == 7420

    odom = WheelOdom(left_mmps=-250, right_mmps=310, pwm_l_permille=-500, pwm_r_permille=620)
    raw_odom = pack_wheel_odom(odom)
    assert unpack_wheel_odom(raw_odom) == odom
    d_odom = smartcar_dbc.get_message_by_frame_id(CAN_ID_WHEEL_ODOM).decode(raw_odom)
    assert d_odom["left_mmps"] == -250 and d_odom["pwm_r_permille"] == 620

    hb = DiagHeartbeat(fsm_state=FSM_READY, can_tec=0, can_rec=1, min_stack_words=88, free_heap_kb=20, uptime_s=42)
    raw_hb = pack_diag_heartbeat(hb)
    assert unpack_diag_heartbeat(raw_hb) == hb
    d_hb = smartcar_dbc.get_message_by_frame_id(CAN_ID_DIAG_HEARTBEAT).decode(raw_hb)
    assert d_hb["fsm_state"] == "READY"
    assert d_hb["uptime_s"] == 42

    hb_stop = DiagHeartbeat(fsm_state=FSM_SENSOR_STOP, can_tec=0, can_rec=0, min_stack_words=88, free_heap_kb=20, uptime_s=50)
    d_hb_stop = smartcar_dbc.get_message_by_frame_id(CAN_ID_DIAG_HEARTBEAT).decode(pack_diag_heartbeat(hb_stop))
    assert d_hb_stop["fsm_state"] == "SENSOR_STOP"
