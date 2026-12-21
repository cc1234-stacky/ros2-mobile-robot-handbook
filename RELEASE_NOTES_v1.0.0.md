# SmartCar Full-Stack Robotics Engineering Suite `v1.0.0`

**Author**: c | [CSDN 配套硬件调试长文](https://blog.csdn.net/husshhssh/article/details/172630502)

`v1.0.0` marks the complete, CI-verified end-to-end release of the **SmartCar differential-drive mobile robot** covering **Custom 2-Layer PCB → 19-Part 3D CAD & 2D Drawings → Custom Embedded C Firmware → Monocular 2D Vision & 3D Spatial Reconstruction → ROS 2 Humble `colcon` Package**.

---

## Highlights Included in `v1.0.0`

- **Self-Designed 2-Layer PCB (`SmartCar Carrier V1.0`, `100 × 70 mm`)**
  - Strict geometric DRC: **33 parts, 110 pads, 28/28 nets routed, 0 shorts, 0 clearance violations**.
  - Partitioned `7.4V` motor / `5V` logic rails, `R0 (0 Ω)` star-ground bridge, `1000 μF` anti-brown-out buffer, poka-yoke silkscreen headers, `TP1–TP5` DFT test points, full `hardware/BOM.csv` (24 items / 37 parts), and 1-click JLCEDA Pro / KiCad import package (`hardware/SmartCar_Carrier_V1/SmartCar_Carrier_V1_JLCEDA_Import.zip`).
  - Documented power-tree thermal budget (LM7805 `Tj_max = 67.8 °C ≪ 125 °C`) & 4-stage Bring-Up acceptance checklist (`docs/08-power-budget-and-bringup-report.md`).
- **Mechanical CAD, 2D Drawings & ROS 2 URDF**
  - **3 FDM 0-DFM support-free brackets** (`.STEP` + watertight `.STL` + Build123d scripts): 4-ch IR anti-glare shroud, HC-SR04 `+4°` upward mount, and `-25°` USB camera look-ahead mount.
  - **19-part full-vehicle 3D assembly** (`mechanical/smartcar_full_assembly.step`): OpenCASCADE verified **171/171 solid pairs, 0 collisions, 22 surface contacts, 0 floating parts** + XZ cross-section render.
  - **ISO A3 1:1 2D Engineering Drawing** (`mechanical/drawings/smartcar_brackets_engineering_drawing.dxf` + `.png`) with `ISO 2768-m` tolerances & title block.
  - **1:1 ROS 2 REP-103 `urdf/smartcar.urdf`** (12 links, 11 joints).
- **Embedded Firmware, ROS 2 `colcon` Stack & Visual 3D Spatial Mapping**
  - Custom Arduino/ATmega328P firmware (`sensor_serial_bridge.ino`): `TB6612FNG` PWM drive, `20 Hz` timed sensor loop (`pulseIn` capped at `25 ms`), bidirectional `$SENS`/`$VEL` XOR frames, `500 ms` software watchdog, and local ultrasonic/invalid-range protection.
  - Closed-loop 2D physics benchmark (`sim/closed_loop_sim.py`): Vision+IR fusion cuts tight-chicane RMSE by **`-19.7%`** (`9.00 → 7.22 mm`) and peak overshoot by **`-30.8%`** (`20.61 → 14.25 mm`).
  - **Monocular Visual 3D Spatial Reconstruction** (`src/vision_3d_mapper_node.py`): Ground IPM + Two-View ORB-SfM triangulation + ONNX dense depth (`Depth Anything V2` / `MiDaS` with live ground-plane self-calibration & outlier/jump guards; legacy synthetic-anchor sim `5.05 mm` RMSE / `0.29%` scale error, *not live ONNX field accuracy*), exporting ROS 2 `PointCloud2`, colored `.PLY`, and 3D voxel `.STL`.
- **Automated Quality Gate (GitHub Actions CI)**
  - `python3 tests/run_all_verification.py`: **6/6 verification suites PASS** (28 unit tests + closed-loop sim + 58 artifacts / 5 STEP / DXF / PLY / URDF / `package.xml` / BOM audit).
