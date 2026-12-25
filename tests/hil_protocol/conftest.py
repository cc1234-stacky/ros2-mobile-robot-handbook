from __future__ import annotations

from pathlib import Path
import uuid

import can
import cantools
import pytest
import serial

from tests.hil_protocol.virtual_ecu import VirtualSmartCarECU

REPO_ROOT = Path(__file__).resolve().parents[2]
DBC_PATH = REPO_ROOT / "firmware" / "stm32f4_freertos_can" / "dbc" / "smartcar_v2.dbc"


@pytest.fixture(scope="session")
def smartcar_dbc():
    return cantools.database.load_file(str(DBC_PATH))


@pytest.fixture
def virtual_can_rig():
    channel = f"smartcar_hil_{uuid.uuid4().hex[:8]}"
    ecu = VirtualSmartCarECU(channel=channel, telemetry_hz=50.0, diag_hz=2.0, watchdog_s=0.50)
    tester = can.Bus(interface="virtual", channel=channel, receive_own_messages=False)
    ecu.start()
    try:
        yield ecu, tester
    finally:
        ecu.stop()
        tester.shutdown()


@pytest.fixture
def uart_loopback():
    ser = serial.serial_for_url("loop://", baudrate=115200, timeout=0.2)
    try:
        yield ser
    finally:
        ser.close()
