# Smart Mobile Robot Full-Stack Engineering Repo (Self-Designed 2-Layer PCB + OpenCV Vision + ROS 2)

[![SmartCar CI](https://github.com/cc1234-stacky/ros2-mobile-robot-handbook/actions/workflows/ci.yml/badge.svg)](https://github.com/cc1234-stacky/ros2-mobile-robot-handbook/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu Linux](https://img.shields.io/badge/Linux-Ubuntu_22.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![OpenCV Vision](https://img.shields.io/badge/Vision-OpenCV_%2F_Python-5C3EE8?logo=opencv&logoColor=white)](./docs/06-vision-perception-guide.md)
[![Custom PCB](https://img.shields.io/badge/Hardware-Self--Designed_2--Layer_PCB_(0--DRC)-00979D)](./hardware/SmartCar_Carrier_V1/)
[![3D CAD Assembly](https://img.shields.io/badge/Mechanical-19--Part_STEP_%2B_URDF_(0--Clash)-1F6FEB)](./docs/07-mechanical-brackets-and-3d-printing.md)
[![CSDN Blog](https://img.shields.io/badge/CSDN-Technical_Blog-FC5531)](https://blog.csdn.net/husshhssh/article/details/172630502)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](./LICENSE)

**Language / 语言**: [简体中文](./README.md) | **English Developer Guide** | **[Quantitative Benchmarks & SIL Fault Injection (`BENCHMARK.md`)](./BENCHMARK.md)** | [CSDN Hardware Debugging Blog](https://blog.csdn.net/husshhssh/article/details/172630502)

---

## ⚡ 3-Minute Interviewer Highlights

| Engineering Pillar | Reproducible Proof & Hard Metrics | Source / Evidence |
| :--- | :--- | :--- |
| **Mechatronics & Hardware** | Self-designed `100×70 mm` 2-layer PCB (**KiCad 8 0-Error / 0-Unconnected DRC** after zone refill, split `PGND/GND` + `0 Ω` star bridge) + **19-part 0-clash 3D assembly (171/171 pairs)** + 3 support-free FDM brackets + ISO A3 `.DXF` + REP-103 `URDF` | [`hardware/`](./hardware/SmartCar_Carrier_V1/) · [`mechanical/`](./mechanical/) · [`urdf/smartcar.urdf`](./urdf/smartcar.urdf) |
| **Multimodal Control & SIL Stress** | Real `TrackAvoidController @ 20 Hz` on `R_min=0.26 m` chicane: Vision+IR fusion cuts RMSE **`-15.9%` (`8.02→6.74 mm`)** & peak overshoot **`-26.2%`**; **SIL fault-injection benchmark** survives **20% UART drop + 150 ms burst, actuator sat/deadzone, +25% gain/asym drift, 1.5 s vision blackout & combined stress (0 false E-stops)**, maps a **28-cell Latency × Gain envelope (22/28 pass; exposes `v/R_min` brown-out cliff)**, and proves 2-frame sonar spike rejection + sustained `NaN` 3-sample creep / 20-sample stop | [`BENCHMARK.md`](./BENCHMARK.md) · [`sim/fault_injection_benchmark.py`](./sim/fault_injection_benchmark.py) |
| **V2.0 Embedded & Systems Stack** | **STM32F407 + FreeRTOS + bxCAN DBC** (**58/58 ASan+UBSan C11 assertions** + Cortex-M4F cross-compile) + **Linux char driver (`kfifo`/`poll`/`ioctl`/DTBO)** + **Qt 6 Widgets/OpenGL/OpenCV GCS** | [`firmware/stm32f4_freertos_can/`](./firmware/stm32f4_freertos_can/) · [`linux_driver/`](./linux_driver/smartcar_sensor_drv/) · [`host_qt/smartcar_gcs/`](./host_qt/smartcar_gcs/) |
| **Automated 10-Job CI Gate** | **71 pytest tests** (`43` OpenCV vision + `18` virtual-bus CAN/UART SIL + `10` SIL fault-injection) + **28 stdlib self-test scenarios & 58-artifact audit** + Arduino/STM32/ROS2/Qt6/Linux `.ko`/KiCad 8 DRC | [`.github/workflows/ci.yml`](./.github/workflows/ci.yml) · [`tests/`](./tests/) |

---

## 1. Overview

This repository delivers a **complete, end-to-end robotics engineering stack and SDK-grade developer handbook** for a differential-drive mobile robot:
- **Self-Designed 2-Layer PCB (`SmartCar Carrier V1.0`, 100×70 mm)**: Strictly DRC-verified (0 shorts, 0 clearance violations, 28/28 nets routed) with partitioned `7.4V` motor / `5V` logic power, `0 Ω` star-ground bridge, `1000 μF` anti-brown-out buffer, poka-yoke silkscreen headers, DFT test points, full `BOM.csv`, 1-click JLCEDA Pro / KiCad import archive, plus power-tree thermal budget & 4-stage Bring-Up sign-off report.
- **19-Part 0-Interference 3D Assembly, 3 FDM Brackets & ROS 2 URDF**: Build123d (OpenCASCADE) solid models exported as ISO-10303-21 `.STEP` + watertight `.STL` (**0 FDM DFM defects**, support-free printing) assembled into a verified **19-part full robot (`171/171` pairs 0 collisions, 22 surface contacts)** with a 1:1 REP-103 [`urdf/smartcar.urdf`](./urdf/smartcar.urdf).
- **Custom Embedded C Firmware, Visual 3D Spatial Mapping & ROS 2 `colcon` Stack**: `TB6612FNG` PWM drive + `$SENS`/`$VEL` XOR UART frames + `500 ms` watchdog brake (with non-finite command rejection), paired with a `colcon build`-ready ROS 2 Humble package (`smartcar_bringup`), 2D closed-loop physics simulator, **monocular 3D spatial reconstruction (`src/vision_3d_mapper_node.py`: Ground IPM + Two-View ORB-SfM + ONNX dense relative depth with live ground-plane self-calibration -> ROS 2 `PointCloud2` / `.PLY` / `.STL`)**, and live **GitHub Actions CI** (including PCB generator reproducibility and KiCad 8 DRC after zone refill).

### Closed-Loop Multimodal Simulation Demo (Real `TrackAvoidController` @ 20 Hz)

![SmartCar Closed-Loop Mission Demo](./docs/assets/smartcar_closed_loop_demo.gif)

On a tight `R = 0.26 m` chicane (`config/robot_params.yaml` defaults + 50 ms UART latency), **Vision Look-Ahead + IR Fusion** cuts simulated tracking RMSE from **`8.02 mm` to `6.74 mm` (`-15.9%`)** and peak overshoot from **`17.19 mm` to `12.69 mm` (`-26.2%`)** (synthetic-track simulation, not on-car measurement) vs. pure IR PID, while seamlessly falling back to IR in sunlight glare, rejecting 5 cm sonar spikes via 5-frame median filtering, braking for obstacles, and stopping on red markers.

<details>
<summary><b>Click to expand 4-Panel Engineering Benchmark (Trajectory / Lateral Error / Sonar Filter / Glare Fallback)</b></summary>

![Closed-Loop Control Benchmark](./docs/assets/pid_vision_closed_loop_benchmark.png)

</details>

### SIL Fault-Injection, Parameter-Drift & 2D Stability-Envelope Benchmark ([`BENCHMARK.md`](./BENCHMARK.md))

Driving the production `TrackAvoidController` directly at 20 Hz ([`sim/fault_injection_benchmark.py`](./sim/fault_injection_benchmark.py)), all 6 realistic fault profiles (20% UART drop + 150 ms burst, `±1.00 rad/s` saturation + deadzone, `+25%` yaw gain + asymmetric pull, 1.5 s vision blackout + adversarial low-confidence offsets, and combined stress) complete the chicane with **0 false E-stops**; severe brown-out saturation (`±0.65 rad/s < v/R_min = 0.96 rad/s`) deterministically triggers the `0.50 s` line-loss fail-safe stop rather than diverging.

![SIL Fault-Injection & Stability Envelope Benchmark](./docs/assets/sil_fault_injection_benchmark.png)

### Monocular Visual 3D Spatial Mapping (`src/vision_3d_mapper_node.py`)

Reconstructs metric 3D physical environments from the `-25°` onboard USB camera using URDF `SE(3)` extrinsics, Ground-Plane IPM + Two-View ORB-SfM triangulation (zero-weight CPU mode) or ONNX dense depth (`Depth Anything V2` / `MiDaS` with live ground-plane self-calibration & outlier/jump guards), exporting ROS 2 `/mapping/pointcloud`, colored **[`mapping/smartcar_3d_scene_map.ply`](./mapping/smartcar_3d_scene_map.ply)** (`2,417` voxels @ 2.5 cm; legacy synthetic-anchor simulation under `--demo-map` config `num_poses=24, stride_px=10` gives RMSE **`5.05 mm`**, scale err **`0.29%`**, *not live ONNX field accuracy*; distinct from `--self-test` Case 5's faster `num_poses=10, stride_px=24` config at `4.99 mm`), and 3D voxel mesh **[`mapping/smartcar_3d_voxel_map.stl`](./mapping/smartcar_3d_voxel_map.stl)**:

![Visual 3D Spatial Reconstruction](./docs/assets/visual_3d_spatial_reconstruction.png)

---

## 2. Self-Designed 2-Layer PCB (`SmartCar Carrier V1.0`)

- **JLCEDA Pro / KiCad Import Archive**: [`hardware/SmartCar_Carrier_V1/SmartCar_Carrier_V1_JLCEDA_Import.zip`](./hardware/SmartCar_Carrier_V1/SmartCar_Carrier_V1_JLCEDA_Import.zip)
- **Complete Bill of Materials (24 line items / 37 parts)**: [`hardware/BOM.csv`](./hardware/BOM.csv)

> **KiCad 8 DRC reproducibility note**: The committed `.kicad_pcb` stores split-zone outlines and routing. CI's `pcb-generate` job regenerates the board in a temp dir, refills the two B.Cu zones via KiCad `pcbnew.ZONE_FILLER`, and runs `kicad-cli pcb drc` (0 errors / 0 unconnected; remaining warnings are footprint-library links and silkscreen). For manual KiCad checks, refill all zones (`B`) before running DRC.

| Bare PCB Top View (Emerald Soldermask, ENIG Gold) | 2-Layer Routed CAD View (Red F.Cu / Blue B.Cu Split Pour) |
| :---: | :---: |
| ![SmartCar Carrier V1.0 Top View](./hardware/SmartCar_Carrier_V1/preview_pcb_board_top.png) | ![SmartCar Carrier V1.0 2D Routing](./hardware/SmartCar_Carrier_V1/preview_pcb_2d.png) |

<details>
<summary><b>Click to expand Full Schematic Preview (SmartCar Carrier V1.0)</b></summary>

![SmartCar Carrier V1.0 Schematic](./hardware/SmartCar_Carrier_V1/preview_schematic.png)

</details>

---

## 2.5 3D-Printable Mechanical Bracket Kit (`mechanical/`, OpenCASCADE 0-DFM Verified)

| 4-Ch IR Anti-Glare Shroud (`94.8×22.8×14.6 mm`) | HC-SR04 `+4°` Mount (`62.0×22.1×30.2 mm`) | `25°` USB Camera Mount (`64.0×34.0×51.5 mm`) |
| :---: | :---: | :---: |
| ![IR Shroud](./mechanical/ir_4ch_light_shroud_views.png) | ![Ultrasonic Mount](./mechanical/ultrasonic_4deg_mount_views.png) | ![Camera Mount](./mechanical/camera_25deg_pitch_mount_views.png) |
| [STEP](./mechanical/ir_4ch_light_shroud.step) · [STL](./mechanical/ir_4ch_light_shroud.stl) · [Script](./mechanical/scripts/build_ir_shroud.py) | [STEP](./mechanical/ultrasonic_4deg_mount.step) · [STL](./mechanical/ultrasonic_4deg_mount.stl) · [Script](./mechanical/scripts/build_ultrasonic_mount.py) | [STEP](./mechanical/camera_25deg_pitch_mount.step) · [STL](./mechanical/camera_25deg_pitch_mount.stl) · [Script](./mechanical/scripts/build_camera_mount.py) |

Full metrology & FDM slicer settings: [07 - Mechanical Brackets, Full Assembly & URDF Guide](./docs/07-mechanical-brackets-and-3d-printing.md) | Combined build-plate preview: [`smartcar_brackets_kit_plate.step`](./mechanical/smartcar_brackets_kit_plate.step) | Full 19-part assembly: [`smartcar_full_assembly.step`](./mechanical/smartcar_full_assembly.step)

| 19-Part Full Assembly (`180×171×163.5 mm`, 0 Collisions) | XZ Cross-Section (Internal Stack-Up & Line-of-Sight Audit) |
| :---: | :---: |
| ![SmartCar Full Assembly](./mechanical/smartcar_full_assembly_views.png) | ![SmartCar XZ Cross-Section](./mechanical/smartcar_full_assembly_section_views.png) |

<details>
<summary><b>Click to expand ISO A3 1:1 2D Mechanical Engineering Drawing (.DXF / ISO 2768-m)</b></summary>

Editable CAD drawing: [`mechanical/drawings/smartcar_brackets_engineering_drawing.dxf`](./mechanical/drawings/smartcar_brackets_engineering_drawing.dxf)

![SmartCar 2D Engineering Drawing](./mechanical/drawings/smartcar_brackets_engineering_drawing.png)

</details>

---

## 3. Quick Start (5-Minute Verification)

### Step 1: Clone & Run One-Command Automated Regression Verification (Zero Hardware Required)

```bash
git clone https://github.com/cc1234-stacky/ros2-mobile-robot-handbook.git
cd ros2-mobile-robot-handbook
python3 tests/run_all_verification.py
```

Verifies all **28/28 zero-dependency unit scenarios** (control, 2D vision zero-dependency self-test of the legacy `VisionLaneProcessor` — the live node's OpenCV pipeline `vision_cv_pipeline.py` is covered separately by synthetic-frame pytest in the CI `vision-tests` job, not by this stdlib suite — UART, 3D visual mapping), the **2D closed-loop kinematic benchmark**, and all **58 engineering artifacts** (including 5 ISO-10303-21 STEP files, 2D DXF drawing, 3D PLY/STL map, ROS 2 `urdf/smartcar.urdf` & `package.xml`, and `BOM.csv`) in < 2 seconds using Python stdlib only — also run automatically on every push via **GitHub Actions CI**. *(Note: this **28 stdlib unit tests / 58 engineering artifacts** count belongs to V1.0 `run_all_verification.py` and is separate from the V2.0 counts in Doc 11: **58/58** C11 `test_firmware_core` assertions and **28/28** `pytest tests/hil_protocol` virtual-bus SIL test cases.)*

### Step 2: Build with `colcon` or Launch Full ROS 2 Stack on Ubuntu 22.04

```bash
# Option A: Standard ROS 2 colcon package build
mkdir -p ~/smartcar_ws/src && ln -s $(pwd) ~/smartcar_ws/src/smartcar_bringup
cd ~/smartcar_ws && colcon build --symlink-install --packages-select smartcar_bringup
source install/setup.bash

# Option B: Direct launch
pip install -r requirements.txt
source /opt/ros/humble/setup.bash
ros2 launch launch/smartcar_full_stack.launch.py
```

### Step 3: Standalone Qt 6 Ground Station ([`host_qt/smartcar_gcs/`](./host_qt/smartcar_gcs/))

A standalone Qt 6 Widgets ground station (independent of ROS 2 / `colcon`) speaks the exact same `$SENS` / `$VEL` XOR UART protocol directly with the MCU, featuring a 2D obstacle/IR scene view, 15 s rolling ultrasonic plot, 20 Hz `$VEL` watchdog keepalive, CSV record/replay, and an editable port box accepting custom device paths (such as `socat` `/tmp/vcar1`):

```bash
# Ubuntu 24.04 deps: sudo apt install qt6-base-dev qt6-serialport-dev cmake g++
cd host_qt/smartcar_gcs
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
QT_QPA_PLATFORM=offscreen ctest --test-dir build --output-on-failure

# No hardware? Run with a virtual serial pair and fake_mcu.py:
socat -d -d pty,raw,echo=0,link=/tmp/vcar0 pty,raw,echo=0,link=/tmp/vcar1
python3 tools/fake_mcu.py /tmp/vcar0
./build/smartcar_gcs   # enter /tmp/vcar1 @ 115200 in the editable Port box
```

> **Verification scope**: Protocol vectors, `SerialWorker` (including Linux `pty` `$SENS`/`$VEL` I/O and peer-close recovery), and UI guards are covered by offscreen QTest in CI (`qt-host` job). **Not yet tested on physical car hardware** — see [`host_qt/smartcar_gcs/README.md`](./host_qt/smartcar_gcs/README.md) for details.

### Step 4: OpenCV Vision Pipeline Tests & Evaluation Harness ([`tools/vision_eval.py`](./tools/vision_eval.py))

The live vision node runs [`src/vision_cv_pipeline.py`](./src/vision_cv_pipeline.py) (trapezoid ROI, fixed/Otsu/adaptive thresholding, resolution-normalized contour filtering, row-centre fit, HSV red marker + template fallback), paired with synthetic-frame pytest regressions and an evaluation harness:

```bash
pip install opencv-python-headless numpy pytest
python3 -m pytest tests/test_vision_pipeline.py -v
python3 tools/vision_eval.py --synthetic   # synthetic harness check (not real-camera accuracy)
```

> **Verification scope**: Both `tests/test_vision_pipeline.py` and `tools/vision_eval.py --synthetic` run on **labelled synthetic frames** (covered by CI `vision-tests` job) to verify geometry and harness wiring; **real-camera frames have not been captured yet** and synthetic numbers must not be quoted as real-world accuracy. See [`tests/data/vision/README.md`](./tests/data/vision/README.md) for collecting a real dataset (`labels.csv`).

---

## 4. Documentation Index

- **[01 - Custom PCB Design, Wiring & Sensor Calibration SOP](./docs/01-hardware-wiring-and-calibration.md)**
- **[02 - Custom MCU Firmware & Bidirectional UART Protocol](./docs/02-serial-protocol-and-firmware.md)**
- **[03 - ROS Multimodal Control API & PID Tuning Guide](./docs/03-ros-pid-control-api-reference.md)**
- **[04 - Hardware, Vision & ROS 8-Case Troubleshooting Guide](./docs/04-troubleshooting-and-faq.md)**
- **[05 - Embodied AI Study Notes: RL, ACT, VLA & LeRobot Verification](./docs/05-embodied-ai-vla-lerobot-notes.md)**
- **[06 - Vision Perception System Guide (OpenCV ROI & Target Detection)](./docs/06-vision-perception-guide.md)**
- **[07 - Parametric 3D-Printable Brackets, 19-Part Assembly & ROS 2 URDF](./docs/07-mechanical-brackets-and-3d-printing.md)**
- **[08 - Power-Tree Thermal Budget & 4-Stage Hardware Bring-Up Report](./docs/08-power-budget-and-bringup-report.md)**
- **[09 - Monocular Visual 3D Spatial Mapping & Dense Point-Cloud Reconstruction](./docs/09-visual-3d-spatial-mapping.md)**
- **[10 - V2.0 Hardware Upgrade Proposal: Power Protection, Buck & J6 Keying (proposal only, V1.0 unchanged)](./docs/10-v2-hardware-power-protection-and-j6-proposal.md)**
- **[11 - V2.0 Engineering Expansion: STM32F407 FreeRTOS/CAN, Linux Char Driver & Pytest SIL](./docs/11-stm32-freertos-can-and-linux-driver.md)** — Portable C11 core (`test_firmware_core` **58/58** host assertions with `-Wall -Wextra -Werror`; Cortex-M4F ELF cross-compile pending CI), register-level STM32F407 BSP + bxCAN DBC, Linux `kfifo`/`poll`/`ioctl` `hrtimer`-simulated char driver & DT Overlay (UAPI selftest PASS), and `python-can` + `pyserial` virtual-bus SIL suite (`pytest tests/hil_protocol` **28/28 PASS**, 95% coverage on tested modules; separate from Step 1's 28 stdlib unit tests / 58 artifact audit)

---

## 5. Author & Links

- **Author**: c
- **GitHub**: [@cc1234-stacky](https://github.com/cc1234-stacky)
- **CSDN Hardware Debugging Blog**: [Smart Mobile Robot Full Technical Guide & Troubleshooting](https://blog.csdn.net/husshhssh/article/details/172630502)
- **License**: [MIT License](./LICENSE)
