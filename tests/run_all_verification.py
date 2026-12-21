#!/usr/bin/env python3
"""
One-Command Automated Regression, Closed-Loop Sim, 3D Visual Mapping & Engineering-Artifact Suite.

Runs in < 2 seconds using Python stdlib only (executed automatically by GitHub Actions CI):
  1. Multimodal PID & obstacle avoidance controller self-test (9 scenarios)
  2. Monocular OpenCV 2D vision perception self-test (4 scenarios)
  3. Bidirectional UART $SENS / $VEL XOR protocol self-test (7 scenarios)
  4. 2D differential-drive closed-loop kinematic simulation benchmark
  5. Monocular visual 3D spatial reconstruction & metric triangulation self-test (8 scenarios)
  6. Full PCB, Mechanical CAD (STEP + DXF), Visual 3D Map (PLY/STL), ROS 2 URDF/Pkg, BOM & Docs audit

Usage:
  python3 tests/run_all_verification.py
"""

from __future__ import annotations

import csv
import os
import subprocess
import sys
import xml.etree.ElementTree as ET


REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def run_step(label: str, cmd: list[str]) -> bool:
    print(f"\n=== [{label}] ===", flush=True)
    res = subprocess.run(cmd, cwd=REPO_ROOT)
    ok = res.returncode == 0
    print(f"-> Result: {'PASS' if ok else 'FAIL'} (exit={res.returncode})", flush=True)
    return ok


def check_repo_artifacts() -> bool:
    print("\n=== [6/6 PCB, 3D/2D CAD, Visual 3D Map, ROS 2 URDF/Pkg, BOM & Docs Audit] ===")
    required_files = [
        "README.md",
        "README_EN.md",
        "RELEASE_NOTES_v1.0.0.md",
        ".github/workflows/ci.yml",
        "package.xml",
        "setup.py",
        "setup.cfg",
        "resource/smartcar_bringup",
        "smartcar_bringup/__init__.py",
        "smartcar_bringup/entrypoints.py",
        "config/robot_params.yaml",
        "urdf/smartcar.urdf",
        "sim/closed_loop_sim.py",
        "src/vision_3d_mapper_node.py",
        "mapping/smartcar_3d_scene_map.ply",
        "mapping/smartcar_3d_voxel_map.stl",
        "firmware/sensor_serial_bridge/sensor_serial_bridge.ino",
        "hardware/BOM.csv",
        "hardware/SmartCar_Carrier_V1/smartcar_carrier_v1.kicad_pro",
        "hardware/SmartCar_Carrier_V1/smartcar_carrier_v1.kicad_sch",
        "hardware/SmartCar_Carrier_V1/smartcar_carrier_v1.kicad_pcb",
        "hardware/SmartCar_Carrier_V1/SmartCar_Carrier_V1_JLCEDA_Import.zip",
        "hardware/SmartCar_Carrier_V1/preview_schematic.png",
        "hardware/SmartCar_Carrier_V1/preview_pcb_2d.png",
        "hardware/SmartCar_Carrier_V1/preview_pcb_board_top.png",
        "mechanical/ir_4ch_light_shroud.step",
        "mechanical/ir_4ch_light_shroud.stl",
        "mechanical/ir_4ch_light_shroud_views.png",
        "mechanical/ultrasonic_4deg_mount.step",
        "mechanical/ultrasonic_4deg_mount.stl",
        "mechanical/ultrasonic_4deg_mount_views.png",
        "mechanical/camera_25deg_pitch_mount.step",
        "mechanical/camera_25deg_pitch_mount.stl",
        "mechanical/camera_25deg_pitch_mount_views.png",
        "mechanical/smartcar_brackets_kit_plate.step",
        "mechanical/smartcar_full_assembly.step",
        "mechanical/smartcar_full_assembly_views.png",
        "mechanical/smartcar_full_assembly_section_views.png",
        "mechanical/drawings/smartcar_brackets_engineering_drawing.dxf",
        "mechanical/drawings/smartcar_brackets_engineering_drawing.png",
        "mechanical/scripts/build_ir_shroud.py",
        "mechanical/scripts/build_ultrasonic_mount.py",
        "mechanical/scripts/build_camera_mount.py",
        "mechanical/scripts/build_full_assembly.py",
        "mechanical/scripts/generate_2d_drawings.py",
        "launch/smartcar_full_stack.launch.py",
        "docs/01-hardware-wiring-and-calibration.md",
        "docs/02-serial-protocol-and-firmware.md",
        "docs/03-ros-pid-control-api-reference.md",
        "docs/04-troubleshooting-and-faq.md",
        "docs/05-embodied-ai-vla-lerobot-notes.md",
        "docs/06-vision-perception-guide.md",
        "docs/07-mechanical-brackets-and-3d-printing.md",
        "docs/08-power-budget-and-bringup-report.md",
        "docs/09-visual-3d-spatial-mapping.md",
        "docs/assets/pid_vision_closed_loop_benchmark.png",
        "docs/assets/smartcar_closed_loop_demo.gif",
        "docs/assets/visual_3d_spatial_reconstruction.png",
    ]
    missing = [f for f in required_files if not os.path.isfile(os.path.join(REPO_ROOT, f))]
    if missing:
        print("  [FAIL] Missing files:", missing)
        return False

    # 1. Verify ISO-10303-21 STEP solid headers
    step_files = [f for f in required_files if f.endswith(".step")]
    for sf in step_files:
        with open(os.path.join(REPO_ROOT, sf), "r", encoding="utf-8", errors="ignore") as f:
            head = f.read(256)
        if "ISO-10303-21;" not in head:
            print(f"  [FAIL] Invalid STEP header in {sf}")
            return False

    # 2. Verify AutoCAD DXF & PLY headers
    with open(os.path.join(REPO_ROOT, "mechanical/drawings/smartcar_brackets_engineering_drawing.dxf"), "r", encoding="utf-8", errors="ignore") as f:
        dxf_head = f.read(256)
    if "SECTION" not in dxf_head or "HEADER" not in dxf_head:
        print("  [FAIL] Invalid DXF header")
        return False

    with open(os.path.join(REPO_ROOT, "mapping/smartcar_3d_scene_map.ply"), "r", encoding="utf-8", errors="ignore") as f:
        ply_head = f.read(256)
    if not ply_head.startswith("ply") or "element vertex" not in ply_head:
        print("  [FAIL] Invalid PLY point cloud header")
        return False

    # 3. Verify ROS 2 URDF XML validity & link/joint structure
    urdf_root = ET.parse(os.path.join(REPO_ROOT, "urdf", "smartcar.urdf")).getroot()
    links = urdf_root.findall("link")
    joints = urdf_root.findall("joint")
    if urdf_root.tag != "robot" or len(links) < 10 or len(joints) < 9:
        print(f"  [FAIL] Unexpected URDF topology: tag={urdf_root.tag}, links={len(links)}, joints={len(joints)}")
        return False

    # 4. Verify ROS 2 package.xml format 3 manifest
    pkg_root = ET.parse(os.path.join(REPO_ROOT, "package.xml")).getroot()
    if pkg_root.tag != "package" or pkg_root.attrib.get("format") != "3":
        print("  [FAIL] Invalid ROS 2 package.xml manifest")
        return False

    # 5. Verify BOM.csv parseability
    bom_path = os.path.join(REPO_ROOT, "hardware", "BOM.csv")
    with open(bom_path, "r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    total_qty = sum(int(r["Qty"]) for r in rows)

    print(f"  [PASS] All {len(required_files)} required project artifacts verified.")
    print(f"  [PASS] All {len(step_files)} ISO-10303-21 STEP solids + 2D DXF blueprint + 3D PLY/STL map verified.")
    print(f"  [PASS] ROS 2 URDF verified: {len(links)} links, {len(joints)} joints (REP-103).")
    print(f"  [PASS] ROS 2 package.xml (format 3) & BOM.csv verified: {len(rows)} line items, {total_qty} total parts.")

    # 6. Cross-file geometry consistency (firmware/sim must match URDF/CAD)
    def read(rel):
        with open(os.path.join(REPO_ROOT, rel), encoding="utf-8") as f:
            return f.read()
    checks = [
        ("firmware wheel track 0.145", "WHEEL_BASE_M            = 0.145f" in read("firmware/sensor_serial_bridge/sensor_serial_bridge.ino")),
        ("sim IR offset 0.062", "IR_OFFSET_X_M = 0.062" in read("sim/closed_loop_sim.py")),
        ("sim US offset 0.074", "US_OFFSET_X_M = 0.074" in read("sim/closed_loop_sim.py")),
        ("no tone() in firmware", "tone(BEEP" not in read("firmware/sensor_serial_bridge/sensor_serial_bridge.ino")),
        ("no hardcoded Windows paths in scripts", "d:\\" not in read("hardware/generate_smartcar_pcb.py") and "d:\\" not in read("mechanical/scripts/build_full_assembly.py")),
        ("firmware invalid-range local protection", "invalidRangeStreak" in read("firmware/sensor_serial_bridge/sensor_serial_bridge.ino")),
        ("bridge encodes NaN/Inf safely", "math.isfinite" in read("src/serial_bridge_node.py")),
        ("PID latches vision_target", "update_vision_target" in read("src/pid_track_avoid_node.py")),
        ("ONNX model contract validation wired", "validate_depth_model_file" in read("src/vision_3d_mapper_node.py") and "depth_output_kind" in read("src/vision_3d_mapper_node.py")),
        ("ONNX model weights excluded from git", "models/*.onnx" in read(".gitignore")),
        ("firmware rejects non-finite $VEL values", "isfinite(linX)" in read("firmware/sensor_serial_bridge/sensor_serial_bridge.ino")),
        ("CI regenerates PCB and runs KiCad 8 DRC after zone refill",
         "pcb-generate" in read(".github/workflows/ci.yml")
         and "ZONE_FILLER" in read(".github/workflows/ci.yml")
         and "kicad-cli pcb drc" in read(".github/workflows/ci.yml")),
    ]
    for name, ok in checks:
        if not ok:
            print(f"  [FAIL] Consistency check: {name}")
            return False
    print("  [PASS] Cross-file geometry / safety consistency verified.")
    return True


def main() -> int:
    py = sys.executable
    results = [
        run_step("1/6 Multimodal PID & Avoidance Control Self-Test", [py, "src/pid_track_avoid_node.py", "--self-test"]),
        run_step("2/6 Monocular 2D Vision Perception Self-Test", [py, "src/vision_lane_detector.py", "--self-test"]),
        run_step("3/6 UART $SENS / $VEL Protocol Self-Test", [py, "src/serial_bridge_node.py", "--self-test"]),
        run_step("4/6 2D Differential-Drive Closed-Loop Simulation", [py, "sim/closed_loop_sim.py", "--verify"]),
        run_step("5/6 Monocular Visual 3D Spatial Mapping Self-Test", [py, "src/vision_3d_mapper_node.py", "--self-test"]),
        check_repo_artifacts(),
    ]
    print("\n============================================================")
    if all(results):
        print("[ALL CHECKS PASSED] 6/6 verification suites succeeded (28 unit tests + closed-loop sim + 3D/2D CAD/PLY/URDF/BOM audit).")
        return 0
    print("[VERIFICATION FAILED] One or more checks did not pass.")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
