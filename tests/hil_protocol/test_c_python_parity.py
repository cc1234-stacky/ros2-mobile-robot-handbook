from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess

import pytest

from tests.hil_protocol.can_codec import (
    CMD_FLAG_ENABLE,
    CmdVel,
    DiagHeartbeat,
    FAULT_ESTOP_LATCHED,
    FSM_READY,
    SensTelemetry,
    WheelOdom,
    pack_cmd_vel,
    pack_diag_heartbeat,
    pack_sens_telemetry,
    pack_wheel_odom,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
FW_DIR = REPO_ROOT / "firmware" / "stm32f4_freertos_can"

# Golden vectors verified directly against C11 build_host/test_firmware_core --dump-vectors
GOLDEN_VECTORS = {
    "CMD_VEL": "FA003EFE020003ED",
    "SENS_TELEMETRY": "6C010601FC1C07A8",
    "WHEEL_ODOM": "1B01D9006202E001",
    "DIAG_HEARTBEAT": "0100026012007D00",
}


def _python_vectors() -> dict[str, str]:
    return {
        "CMD_VEL": pack_cmd_vel(CmdVel(250, -450, CMD_FLAG_ENABLE, 0, 3)).hex().upper(),
        "SENS_TELEMETRY": pack_sens_telemetry(
            SensTelemetry(364, 0x06, FAULT_ESTOP_LATCHED, 7420, 7)
        ).hex().upper(),
        "WHEEL_ODOM": pack_wheel_odom(WheelOdom(283, 217, 610, 480)).hex().upper(),
        "DIAG_HEARTBEAT": pack_diag_heartbeat(
            DiagHeartbeat(FSM_READY, 0, 2, 96, 18, 125)
        ).hex().upper(),
    }


def test_python_matches_golden_c_vectors() -> None:
    assert _python_vectors() == GOLDEN_VECTORS


def test_live_c_binary_matches_python_codec(tmp_path: Path) -> None:
    candidates = [
        FW_DIR / "build_host" / "test_firmware_core.exe",
        FW_DIR / "build_host" / "test_firmware_core",
    ]
    binary = next((p for p in candidates if p.is_file()), None)
    if binary is None:
        if os.environ.get("CI"):
            pytest.fail(
                "Compiled C11 binary build_host/test_firmware_core not found in CI; "
                "refusing to silently skip C/Python protocol parity."
            )
        cc = shutil.which("gcc") or shutil.which("cc")
        if cc is None:
            pytest.skip("Prebuilt test_firmware_core not found and no local C compiler in PATH")
        built = tmp_path / ("test_firmware_core.exe" if os.name == "nt" else "test_firmware_core")
        cmd = [
            cc,
            "-std=c11",
            "-Wall",
            "-Wextra",
            "-Werror",
            f"-I{FW_DIR / 'core'}",
            str(FW_DIR / "core" / "crc8.c"),
            str(FW_DIR / "core" / "can_protocol.c"),
            str(FW_DIR / "core" / "pid.c"),
            str(FW_DIR / "core" / "safety_fsm.c"),
            str(FW_DIR / "tests" / "test_firmware_core.c"),
            "-o",
            str(built),
            "-lm",
        ]
        subprocess.run(cmd, check=True)
        binary = built

    res = subprocess.run([str(binary), "--dump-vectors"], capture_output=True, text=True, check=True)
    c_vectors = {}
    for line in res.stdout.splitlines():
        parts = line.strip().split()
        if len(parts) == 3:
            c_vectors[parts[0]] = parts[2]
    assert c_vectors == _python_vectors()
