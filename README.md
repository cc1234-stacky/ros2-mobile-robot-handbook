# 智能循迹与多传感器避障小车全栈工程（自研双面 PCB + 视觉感知 + Linux / ROS 2 闭环控制）

[![SmartCar CI](https://github.com/cc1234-stacky/ros2-mobile-robot-handbook/actions/workflows/ci.yml/badge.svg)](https://github.com/cc1234-stacky/ros2-mobile-robot-handbook/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![Ubuntu Linux](https://img.shields.io/badge/Linux-Ubuntu_22.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![OpenCV Vision](https://img.shields.io/badge/Vision-OpenCV_%2F_Python-5C3EE8?logo=opencv&logoColor=white)](./docs/06-vision-perception-guide.md)
[![Custom PCB](https://img.shields.io/badge/Hardware-Self--Designed_2--Layer_PCB_(0--DRC)-00979D)](./hardware/SmartCar_Carrier_V1/)
[![3D CAD Assembly](https://img.shields.io/badge/Mechanical-19--Part_STEP_%2B_URDF_(0--Clash)-1F6FEB)](./docs/07-mechanical-brackets-and-3d-printing.md)
[![CSDN Blog](https://img.shields.io/badge/CSDN-硬件调试长文-FC5531)](https://blog.csdn.net/husshhssh/article/details/172630502)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](./LICENSE)

**语言 / Language**: **简体中文** | [English Developer Guide](./README_EN.md) | **[量化基准与 SIL 故障注入压测报告 (`BENCHMARK.md`)](./BENCHMARK.md)** | [CSDN 配套硬件调试长文](https://blog.csdn.net/husshhssh/article/details/172630502)

---

## ⚡ 面试官 3 分钟亮点速览（3-Minute Highlights）

| 工程维度 | 可复现硬指标与交付物 | 源码 / 证据入口 |
| :--- | :--- | :--- |
| **机电一体化硬件闭环** | 自研 `100×70 mm` 双面载板（**KiCad 8 铺铜后 0-Error / 0-Unconnected DRC**，动力/逻辑分地 + `0 Ω` 单点桥接）+ **19 件套 0-干涉 3D 总成（171/171 对 0 碰撞）** + 3 套免支撑 FDM 支架 + ISO A3 `.DXF` + REP-103 `URDF` | [`hardware/`](./hardware/SmartCar_Carrier_V1/) · [`mechanical/`](./mechanical/) · [`urdf/smartcar.urdf`](./urdf/smartcar.urdf) |
| **多模态融合与 SIL 故障压测** | `R_min=0.26 m` S 弯闭环（真实 `TrackAvoidController @ 20 Hz`）：视觉前瞻融合较纯红外 **RMSE `-15.9%`（`8.02→6.74 mm`）、超调 `-26.2%`**；SIL 压测覆盖 **20% UART 丢帧 + 150 ms 突刺 / 执行器饱和死区 / 增益偏置漂移 / 1.5 s 视觉黑屏 / 复合故障 6 项全存活（0 误急停）**、**28 格延迟×增益稳定域扫描（22/28 通过并定位 `v/R_min` 欠压悬崖）**、超声 2 帧毛刺零误刹与持续无回波 `3 帧爬行→20 帧刹停` | [`BENCHMARK.md`](./BENCHMARK.md) · [`sim/fault_injection_benchmark.py`](./sim/fault_injection_benchmark.py) |
| **单目 3D 建图与 OpenCV 感知** | CPU 零权重（IPM + ORB-SfM）与 ONNX 稠密深度双后端，导出 ROS 2 `PointCloud2` / `.PLY` / `.STL`（合成演示 `2,417` 体素）；live 视觉流水线含梯形 ROI、Otsu/自适应二值化与 HSV 红标识别 | [`src/vision_3d_mapper_node.py`](./src/vision_3d_mapper_node.py) · [`src/vision_cv_pipeline.py`](./src/vision_cv_pipeline.py) |
| **V2.0 嵌入式/系统栈拓展** | **STM32F407 + FreeRTOS + bxCAN DBC**（可移植 C11 核心 **58/58 ASan+UBSan 断言** + Cortex-M4F 交叉编译）+ **嵌入式 Linux 字符驱动（`kfifo`/`poll`/`ioctl`/DTBO）** + **独立 Qt 6 Widgets/OpenGL/OpenCV 上位机** | [`firmware/stm32f4_freertos_can/`](./firmware/stm32f4_freertos_can/) · [`linux_driver/`](./linux_driver/smartcar_sensor_drv/) · [`host_qt/smartcar_gcs/`](./host_qt/smartcar_gcs/) |
| **全链路 CI 质量门禁** | GitHub Actions **10 个并行 Job** 全自动运行：**71 个 pytest 用例**（43 视觉 + 18 CAN/UART 虚拟总线 SIL + 10 SIL 故障注入）+ **28 项零依赖场景 & 58 项产物审计** + Arduino/STM32/ROS2/Qt6/Linux `.ko`/KiCad 8 DRC | [`.github/workflows/ci.yml`](./.github/workflows/ci.yml) · [`tests/`](./tests/) |

---

## 1. 项目概述

本仓库为**智能循迹、单目视觉感知与三维空间建模移动小车**的完整全栈开源工程与产品级技术手册，打通了从 **自研双面主控 PCB 载板设计（原理图 + 0-DRC 双面 PCB + BOM + 电源热耗/Bring-Up 验收）** → **整车 19 件套 0-干涉 3D 总成、3 套免支撑 3D 打印支架、ISO A3 2D 工程图纸（`.DXF`）与 ROS 2 URDF** → **自主编写下位机 C 固件（TB6612FNG 驱动 + 双向 XOR 串口协议 + 500 ms 看门狗）** → **USB 单目 OpenCV 巡线、红标识别与三维空间点云/体素重建（`.PLY`/`.STL`/`PointCloud2`）** → **Linux / ROS 2 `colcon` 功能包、2D 闭环物理仿真与 GitHub Actions CI** 的全链路闭环。

### 闭环控制与多模态避障实时仿真演示（直接驱动真实 `TrackAvoidController` @ 20 Hz）

![SmartCar Closed-Loop Mission Demo](./docs/assets/smartcar_closed_loop_demo.gif)

- **紧弯仿真量化对比（合成赛道仿真，非实车实测）（[`sim/closed_loop_sim.py`](./sim/closed_loop_sim.py)，采用 `robot_params.yaml` 默认参数与 1 帧 50 ms 串口延迟）**：在 `R_min = 0.26 m` S 弯赛道上，**视觉前瞻 + 红外融合**相对**纯红外 PID**将横向跟踪 RMSE 从 **`8.02 mm` 降至 `6.74 mm`（`-15.9%`）**、最大过弯超调量从 **`17.19 mm` 降至 `12.69 mm`（`-26.2%`）**；在强光干扰区平滑回退纯红外，并完整验证 5 帧中值滤波剔除 5 cm 超声毛刺、障碍减速/急停与红标停车。

<details>
<summary><b>点击展开查看 4 联工程量化对比曲线（轨迹对比 / 横向误差 / 超声中值滤波 / 强光回退）</b></summary>

![Closed-Loop Control Benchmark](./docs/assets/pid_vision_closed_loop_benchmark.png)

</details>

### SIL 故障注入、参数漂移与二维稳定域压测（[`sim/fault_injection_benchmark.py`](./sim/fault_injection_benchmark.py) · 详见 [`BENCHMARK.md`](./BENCHMARK.md)）

针对实际跑车最易出事故的通信丢帧、电池欠压饱和、左右轮偏航漂移与超声断线盲区，新增可复现的 **SIL 故障注入压测与 28 格二维稳定域扫描**（合成赛道 SIL，直接驱动生产 `TrackAvoidController`）：6 大典型故障工况（含 20% 丢帧 + 150 ms 延迟突刺、饱和死区、+25% 增益偏置、1.5 s 视觉黑屏与多重复合压力）**全部完赛且 0 误急停**；极端欠压饱和（`±0.65 rad/s < v/R_min = 0.96 rad/s`）确定性触发 `0.50 s` 丢线安全刹停而非盲跑发散；5 帧中值窗彻底剔除连续 2 帧 `6 cm` 超声毛刺，并在持续无回波时按 `3 帧爬行 → 20 帧刹停 → 1 帧恢复` 收敛。

![SIL Fault-Injection & Stability Envelope Benchmark](./docs/assets/sil_fault_injection_benchmark.png)

### 单目视觉三维空间建模与稠密点云重建（[`src/vision_3d_mapper_node.py`](./src/vision_3d_mapper_node.py)）

利用小车 `-25°` 摄像头与 URDF `SE(3)` 外参，支持 **CPU 零权重（地面 IPM + 双视图 ORB-SfM 三角化）** 与 **ONNX 稠密深度模型（Depth Anything V2 / MiDaS，live 路径采用地面平面几何自标定 + 离群/跳变保护）** 双后端，将环境重建为 **ROS 2 `PointCloud2`**、彩色点云 **[`mapping/smartcar_3d_scene_map.ply`](./mapping/smartcar_3d_scene_map.ply)**（`2,417` 个 2.5 cm 彩色体素；`--demo-map` 高密度演示配置 `num_poses=24, stride_px=10` 的旧版理想化合成锚点仿真下三维 RMSE **`5.05 mm`**、尺度误差 **`0.29%`**，*不代表 live ONNX 实测精度*；与下文第 4 节 `--self-test` 快速自检配置 `num_poses=10, stride_px=24` 所得 `4.99 mm` 为不同采样配置）及 3D 体素网格 **[`mapping/smartcar_3d_voxel_map.stl`](./mapping/smartcar_3d_voxel_map.stl)**，完整原理与部署见 [09. 单目视觉三维空间建模指南](./docs/09-visual-3d-spatial-mapping.md)：

![Visual 3D Spatial Reconstruction](./docs/assets/visual_3d_spatial_reconstruction.png)

---

## 2. 自研双面 PCB 载板展示（`SmartCar Carrier V1.0`）

为解决早期洞洞板/杜邦线跑车震动松脱、电机起步瞬态压降复位及排针盲插反接问题，本项目自主设计了 **`100 mm × 70 mm` 双面主控与传感集成载板**（严格通过几何铜皮 DRC 检查：**33 器件、110 焊盘、28/28 网络 100% 连通、0 短路、0 间距违例**），并提供**嘉立创 EDA 专业版一键导入工程包**与完整物料清单：

- **嘉立创 EDA 专业版一键导入包**：[`hardware/SmartCar_Carrier_V1/SmartCar_Carrier_V1_JLCEDA_Import.zip`](./hardware/SmartCar_Carrier_V1/SmartCar_Carrier_V1_JLCEDA_Import.zip)（菜单 `文件 → 导入 → KiCad...` 直接导入可编辑原理图与双面 PCB）
- **完整工程物料清单（24 项 / 37 件）**：[`hardware/BOM.csv`](./hardware/BOM.csv)

> **KiCad 8 DRC 复现说明**：仓库内 `.kicad_pcb` 保存分区敷铜边界与走线；CI 的 `pcb-generate` job 在临时目录重新生成 PCB，并用 KiCad `pcbnew.ZONE_FILLER` 重新铺铜后运行 `kicad-cli pcb drc`（0 error / 0 unconnected，剩余为封装库链接与丝印类非阻断 warning）。在 KiCad 中手工验证时请先执行「重新填充所有覆铜（`B`）」再跑 DRC。

| 绿油沉金成品板俯视预览 | 双面 PCB 2D 走线与分区铺铜预览（红顶 / 蓝底） |
| :---: | :---: |
| ![SmartCar Carrier V1.0 Top View](./hardware/SmartCar_Carrier_V1/preview_pcb_board_top.png) | ![SmartCar Carrier V1.0 2D Routing](./hardware/SmartCar_Carrier_V1/preview_pcb_2d.png) |

<details>
<summary><b>点击展开查看完整电路原理图预览（SmartCar Carrier V1.0 Schematic）</b></summary>

![SmartCar Carrier V1.0 Schematic](./hardware/SmartCar_Carrier_V1/preview_schematic.png)

</details>

### 载板核心硬件特性

1. **左区（电源与电机动力区 `7.4V / PGND`）**：`J1` 2S 电池端子 → `SW1` 总开关 → `D1 (SS34)` 防反接 → `C1 (1000 μF / 16V)` 防欠压缓冲电解电容 → `U1 (LM7805)` 稳压 `5V` + `U3 (TB6612FNG)` 双路 H 桥驱动；底层动力地 `PGND` 与逻辑地 `GND` 分区分铜，通过 **`R0 (0 Ω 1206)` 单点共地桥接**。
2. **中区（主控核心区 `5V / GND`）**：`U2` Arduino Nano / ATmega328P 双排插座 + 就近 `100 nF` 去耦电容与电源状态指示灯，引脚与固件 `sensor_serial_bridge.ino` 1:1 严格一致。
3. **右区（防呆传感、驱动与 DFT 测试区）**：`J6`（UART）、`J5`（四路红外）、`J4`（HC-SR04 超声）、`BZ1` 无源蜂鸣器经 `Q1 (S8050)` 三极管 + `D2 (1N4148)` 续流保护驱动；底边预留 `TP1 ~ TP5`（`+7.4V / +5V / GND / US_ECHO / UART_TX`）示波器/万用表测试焊盘与 4 个 M3 安装孔。

---

## 2.5 3D 可打印机械支架套件（`mechanical/`，OpenCASCADE B-Rep 0-DFM 校验）

为配合自研载板实现光学遮光、声学仰角标定与视觉俯仰前瞻的可靠装配，本项目使用开源参数化 CAD 引擎 **Build123d (OpenCASCADE)** 建模了 **3 套免支撑 3D 可打印结构支架**（均通过 `gemcad_check_step` FDM DFM 检查：**最小壁厚 `≥ 2.0 mm`、超 `45°` 悬垂 `< 1.9%`、0 尖锐薄边、100% 水密流形**），完整尺寸与切片参数详见 [07. 3D 可打印机械结构支架设计与制造规范](./docs/07-mechanical-brackets-and-3d-printing.md)：

| 四路红外遮光防串扰护罩 (`94.8×22.8×14.6 mm`) | HC-SR04 `+4°` 上仰支架 (`62.0×22.1×30.2 mm`) | USB 摄像头 `25°` 俯仰支架 (`64.0×34.0×51.5 mm`) |
| :---: | :---: | :---: |
| ![IR Shroud](./mechanical/ir_4ch_light_shroud_views.png) | ![Ultrasonic Mount](./mechanical/ultrasonic_4deg_mount_views.png) | ![Camera Mount](./mechanical/camera_25deg_pitch_mount_views.png) |
| [STEP](./mechanical/ir_4ch_light_shroud.step) · [STL](./mechanical/ir_4ch_light_shroud.stl) · [Script](./mechanical/scripts/build_ir_shroud.py) | [STEP](./mechanical/ultrasonic_4deg_mount.step) · [STL](./mechanical/ultrasonic_4deg_mount.stl) · [Script](./mechanical/scripts/build_ultrasonic_mount.py) | [STEP](./mechanical/camera_25deg_pitch_mount.step) · [STL](./mechanical/camera_25deg_pitch_mount.stl) · [Script](./mechanical/scripts/build_camera_mount.py) |

> **三件套合版预览 STEP**（同铺热床 `Z=0`，总实体体积 `39.85 cm³`）：[`mechanical/smartcar_brackets_kit_plate.step`](./mechanical/smartcar_brackets_kit_plate.step)

### 整车 19 件套 3D 装配总成（0 干涉审计）与 ROS 2 `URDF`

将双层车架、铜柱、电机轮系、2S 电池、自研 PCB 与上述 3 套支架按真实物理坐标完成全装配（[`smartcar_full_assembly.step`](./mechanical/smartcar_full_assembly.step)，OpenCASCADE 实测 **`171/171` 对 0 碰撞干涉、22 处面接触、0 悬浮散件**），并 1:1 映射为标准 ROS 2 REP-103 模型 **[`urdf/smartcar.urdf`](./urdf/smartcar.urdf)**：

| 整车 19 件套四视图 (`180×171×163.5 mm`) | XZ 中心纵剖视图（内部电池/PCB/视线裕量审计） |
| :---: | :---: |
| ![SmartCar Full Assembly](./mechanical/smartcar_full_assembly_views.png) | ![SmartCar XZ Cross-Section](./mechanical/smartcar_full_assembly_section_views.png) |

<details>
<summary><b>点击展开查看 ISO A3 标准 2D 机械工程三视图与公差图纸（.DXF 可编辑）</b></summary>

- **AutoCAD / QCAD 2D 工程图源文件**：[`mechanical/drawings/smartcar_brackets_engineering_drawing.dxf`](./mechanical/drawings/smartcar_brackets_engineering_drawing.dxf)（`Scale 1:1`, `ISO 2768-m / FDM ±0.20 mm`）

![SmartCar 2D Engineering Drawing](./mechanical/drawings/smartcar_brackets_engineering_drawing.png)

</details>

---

## 3. 系统分层架构

```mermaid
flowchart LR
    subgraph CustomPCB["自研双面 PCB 载板与自主 C 固件 (SmartCar Carrier V1.0)"]
        IR["四路光电反射红外阵列 (J5)\n(贴地黑线零延迟兜底)"]
        US["HC-SR04 超声波传感器 (J4)\n(ToF 前方障碍物测距)"]
        MCU["载板主控 MCU (U2)\n(20Hz 非阻塞采集 + 500ms 看门狗)"]
        BEEP["无源蜂鸣器 (BZ1 + Q1/D2)\n(600Hz 预警 / 2kHz 急停)"]
        DRV["TB6612FNG 电机驱动 (U3)\n(7.4V 动力分区 + R0 单点共地)"]
        IR -->|防呆端子 GPIO D4..D7| MCU
        US -->|Trig D12 / Echo D13| MCU
        MCU -->|PWM D8| BEEP
        MCU -->|PWMA/B + AIN/BIN| DRV
    end

    subgraph Vision["视觉感知子系统 (USB Camera + OpenCV)"]
        CAM["USB 单目摄像头\n(640x480 @ 30fps MJPG)"]
        VNODE["vision_lane_detector\n(底部 ROI 巡线 + HSV 红标识别)"]
        CAM -->|V4L2 视频流| VNODE
    end

    subgraph Host["上位机多模态融合与控制层 (Ubuntu Linux + ROS 2)"]
        BRIDGE["serial_bridge_node\n($SENS 解析 / $VEL 编码)"]
        CTRL["pid_track_avoid_node\n(视觉前瞻融合 + 中值滤波 + 三级避障)"]
        BRIDGE -->|/ultrasonic/range\n/ir/line_mask| CTRL
        VNODE -->|/vision/lane_offset\n/vision/target_flag| CTRL
        CTRL -->|/cmd_vel Twist| BRIDGE
    end

    MCU <-->|"UART 串口 (115200 bps)\n$SENS / $VEL 双向 XOR 校验帧"| BRIDGE
```

---

## 4. 5 分钟快速验证（Quick Start）

### 步骤 1：克隆仓库并运行一键自动化回归验证（无需真机硬件或摄像头）

仓库提供**分层自动化验证体系**（已接入 GitHub Actions CI **10 个并行 Job**）：
- **零依赖综合回归（`tests/run_all_verification.py`）**：仅用 Python 标准库在 `< 2 s` 内执行控制闭环（9 场景）、2D 视觉旧版自检（4 场景）、双向串口协议（7 场景）、2D 闭环物理仿真、单目视觉 3D 空间重建（8 场景）共 **28 项零依赖自检场景**，并核验全部 **58 项工程产物**（STEP/DXF/PLY/STL/URDF/BOM）。
- **Pytest 专项套件（共 71 tests）**：[`tests/test_vision_pipeline.py`](./tests/test_vision_pipeline.py)（43 项 OpenCV 合成帧用例）+ [`tests/hil_protocol/`](./tests/hil_protocol/)（18 个虚拟 CAN/UART SIL 测试函数）+ [`tests/test_fault_injection_sil.py`](./tests/test_fault_injection_sil.py)（10 项 SIL 故障注入与稳定域压测用例），与 V2.0 STM32 C11 核心的 **58/58 断言** 各自独立计数、互不重复。

```bash
git clone https://github.com/cc1234-stacky/ros2-mobile-robot-handbook.git
cd ros2-mobile-robot-handbook
python3 tests/run_all_verification.py
python3 sim/fault_injection_benchmark.py --verify
```

**预期终端输出摘要**：

```text
=== [1/6 Multimodal PID & Avoidance Control Self-Test] ===  -> PASS (9/9)
=== [2/6 Monocular 2D Vision Perception Self-Test] ===      -> PASS (4/4)
=== [3/6 UART $SENS / $VEL Protocol Self-Test] ===          -> PASS (7/7)
=== [4/6 2D Differential-Drive Closed-Loop Simulation] ===  -> PASS (RMSE -15.9%, Peak -26.2%)
=== [5/6 Monocular Visual 3D Spatial Mapping Self-Test] === -> PASS (8/8, 3D RMSE 4.99 mm)
=== [6/6 PCB, 3D/2D CAD, Visual 3D Map, ROS 2 URDF/Pkg, BOM & Docs Audit] ===
  [PASS] All 58 required project artifacts verified.
  [PASS] All 5 ISO-10303-21 STEP solids + 2D DXF blueprint + 3D PLY/STL map verified.
  [PASS] ROS 2 URDF verified: 12 links, 11 joints (REP-103).
  [PASS] ROS 2 package.xml (format 3) & BOM.csv verified: 24 line items, 37 total parts.
============================================================
[ALL CHECKS PASSED] 6/6 verification suites succeeded (28 stdlib self-test scenarios + closed-loop sim + 58-artifact audit).
[SIL FAULT-INJECTION BENCHMARK] ALL ASSERTIONS PASSED (6 fault runs + brownout fail-safe + sonar FSM + 22/28 2D envelope).
```

> **3D RMSE 口径说明**：第 1 节的 `5.05 mm` 来自 `--demo-map` 高密度演示配置（`num_poses=24, stride_px=10`，生成 `2,417` 体素）；此处 `4.99 mm` 来自 `--self-test` Case 5 快速回归配置（`num_poses=10, stride_px=24`，生成 `1,108` 体素），二者对应不同采样配置。

### 步骤 2：在 Ubuntu + ROS 2 Humble 上编译安装或一键拉起全栈节点

```bash
# 方式 A：标准 ROS 2 colcon 工作空间编译安装（含 smartcar_bringup 节点与 URDF）
mkdir -p ~/smartcar_ws/src && ln -s $(pwd) ~/smartcar_ws/src/smartcar_bringup
cd ~/smartcar_ws && colcon build --symlink-install --packages-select smartcar_bringup
source install/setup.bash

# 方式 B：直接通过 Launch 文件拉起三节点全栈
pip install -r requirements.txt
source /opt/ros/humble/setup.bash
ros2 launch launch/smartcar_full_stack.launch.py
```

### 步骤 3：独立 Qt 6 上位机（[`host_qt/smartcar_gcs/`](./host_qt/smartcar_gcs/)）编译、测试与虚拟串口联调

仓库提供独立于 ROS 2 `colcon` 的 **Qt 6 Widgets 地面站上位机**，直接通过同一套 `$SENS` / `$VEL` 异或串口协议与下位机通信，提供 2D 障碍物与四路红外场景视图、15 s 实时超声曲线、20 Hz 速度指令保活、CSV 录制/回放，以及支持手动输入虚拟串口路径（如 `socat` 创建的 `/tmp/vcar1`）的可编辑端口选择框：

```bash
# Ubuntu 24.04 依赖：sudo apt install qt6-base-dev qt6-serialport-dev cmake g++
cd host_qt/smartcar_gcs
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
QT_QPA_PLATFORM=offscreen ctest --test-dir build --output-on-failure

# 无真机时配合虚拟串口与模拟下位机联调：
socat -d -d pty,raw,echo=0,link=/tmp/vcar0 pty,raw,echo=0,link=/tmp/vcar1
python3 tools/fake_mcu.py /tmp/vcar0
./build/smartcar_gcs   # 在 Port 输入框填写 /tmp/vcar1 @ 115200
```

> **当前验证口径**：Qt 6 上位机已完成协议向量、串口工作线程（含 Linux `pty` `$SENS`/`$VEL` 收发与断链恢复）及 UI 行为的自动化 QTest（CI `qt-host` job 覆盖）；**尚未连接真实小车硬件做实机联调**，详细说明见 [`host_qt/smartcar_gcs/README.md`](./host_qt/smartcar_gcs/README.md)。

### 步骤 4：OpenCV 视觉流水线单测与评测脚本（[`tools/vision_eval.py`](./tools/vision_eval.py)）

live 视觉节点实际调用 [`src/vision_cv_pipeline.py`](./src/vision_cv_pipeline.py)（梯形 ROI、fixed/Otsu/adaptive 二值化、轮廓形状与按行中心线拟合、HSV 红标与模板回退），配套合成帧回归单测与离线评测脚本：

```bash
pip install opencv-python-headless numpy pytest
python3 -m pytest tests/test_vision_pipeline.py -v
python3 tools/vision_eval.py --synthetic   # 合成帧 harness 回归校验（非实车精度）
```

> **当前验证口径**：`tests/test_vision_pipeline.py` 与 `tools/vision_eval.py --synthetic` 均基于**合成标注图像**（CI `vision-tests` job 覆盖），用于校验算法几何逻辑与评测管线，**不代表实车摄像头实测精度**；真实帧需按 [`tests/data/vision/README.md`](./tests/data/vision/README.md) 采集并标注 `labels.csv` 后再运行 `python3 tools/vision_eval.py`。

---

## 5. 核心通信接口速览

| 层级 | 接口 / 帧名称 | 数据格式 / 消息类型 | 方向 | 说明 |
| :--- | :--- | :--- | :---: | :--- |
| **自研板串口** | `$SENS` 遥测帧 | `$SENS,<dist_cm>,<ir_mask>,<xor_hex>\n` | MCU → Host | `115200 bps`，`20 Hz` 周期发送测距与四路循迹位 |
| **自研板串口** | `$VEL` 速度指令帧 | `$VEL,<lin_x>,<ang_z>,<xor_hex>\n` | Host → MCU | 下发差速指令；超过 `500 ms` 未收到合法帧触发看门狗刹停 |
| **ROS 话题** | `/vision/lane_offset` | `geometry_msgs/msg/Vector3` | Pub / Sub | `x` 为归一化视觉横向偏差 `[-1.0, +1.0]`，`y` 为置信度 `[0.0, 1.0]` |
| **ROS 话题** | `/vision/target_flag` | `std_msgs/msg/Bool` | Pub / Sub | 视觉 ROI 内检测到红色停车/目标标志物标志位 |
| **ROS 话题** | `/mapping/pointcloud` | `sensor_msgs/msg/PointCloud2` | Pub / Sub | 单目视觉实时重建的 3D 彩色空间体素点云（`odom` 坐标系，RViz2 可视化） |
| **ROS 话题** | `/ultrasonic/range` | `sensor_msgs/msg/Range` | Pub / Sub | 前方障碍物原始距离（单位：`m`；5 帧中值滤波在 PID 节点内完成，无回波时为 `NaN`（无效）） |
| **ROS 话题** | `/ir/line_mask` | `std_msgs/msg/UInt8` | Pub / Sub | 四路红外循迹状态位掩码（`bit3~bit0` 对应左外至右外探头） |
| **ROS 话题** | `/cmd_vel` | `geometry_msgs/msg/Twist` | Pub / Sub | 底盘线速度 `linear.x` (m/s) 与转向角速度 `angular.z` (rad/s) |

---

## 6. 技术文档分册导航

| 章节 | 文档链接 | 适用场景与核心内容 |
| :---: | :--- | :--- |
| **01** | [自研 PCB 载板设计、接线规范与传感器标定手册](./docs/01-hardware-wiring-and-calibration.md) | `SmartCar Carrier V1.0` 原理图/双面 PCB/防呆规范、BOM 索引、引脚映射表与上电前安全清单 |
| **02** | [下位机自主固件设计与双向串口通信协议规范](./docs/02-serial-protocol-and-firmware.md) | 20 Hz 非阻塞超声采样、TB6612FNG 差速驱动、`$SENS`/`$VEL` 异或校验帧与 `500 ms` 看门狗保护 |
| **03** | [上位机 ROS 多模态融合控制接口与 PID 整定指南](./docs/03-ros-pid-control-api-reference.md) | 视觉与红外融合加权方程、置信度自动回退机制、YAML 参数表与现场 PID 调参三步法 |
| **04** | [小车真机与视觉联调常见故障排查手册 (Troubleshooting)](./docs/04-troubleshooting-and-faq.md) | 汇总串口权限、强光红外/视觉过曝、超声跳变、电机欠压复位、USB 摄像头卡顿等 8 类高频故障排障 |
| **05** | [具身智能拓展学习笔记：RL / ACT / VLA 与 LeRobot 仿真验证](./docs/05-embodied-ai-vla-lerobot-notes.md) | 对比经典 PID、强化学习运控、ACT 模仿学习与 VLA 架构分工，提供 Ubuntu 下 LeRobot 隔离部署指南 |
| **06** | [视觉感知系统开发指南（OpenCV ROI 巡线与目标识别）](./docs/06-vision-perception-guide.md) | 摄像头安装倾角标定、OpenCV 图像处理流水线、HSV 红标识别、视觉-红外互补融合与自测验证 |
| **07** | [3D 可打印机械结构支架、整车 19 件套总成与 URDF 规范](./docs/07-mechanical-brackets-and-3d-printing.md) | 3 套免支撑 FDM 支架的 Build123d 建模与 0-DFM 审计、整车 19 件套 0-干涉总成、剖视图及 ROS 2 URDF |
| **08** | [电源树功耗热耗校核与单板 Bring-Up 调试验收规范](./docs/08-power-budget-and-bringup-report.md) | 2S 电源树功耗预算、LM7805 压差温升与 V2.0 演进分析、1000 μF 瞬态计算、4 阶段 Bring-Up 与复测闭环模板 |
| **09** | [单目视觉三维空间建模与稠密点云/体素建图指南](./docs/09-visual-3d-spatial-mapping.md) | 针孔 `SE(3)` 外参反投影、双视图 ORB-SfM 三角化、ONNX 深度模型契约/哈希校验 + 地面平面自标定（含离群/跳变保护）、`.PLY`/`.STL`/RViz2 3D 建图 |
| **10** | [V2.0 硬件改板建议：电源保护、Buck 升级与 J6 防呆](./docs/10-v2-hardware-power-protection-and-j6-proposal.md) | 仅建议文档（不改已签核 V1.0 PCB）：3 A PTC/保险丝、PMOS 防反接、5 V Buck、低电压检测、J6 去 5 V 防呆、BOM 草案与验证清单 |
| **11** | [V2.0 工程进阶：STM32F407 FreeRTOS/CAN、Linux 字符驱动与 Pytest SIL](./docs/11-stm32-freertos-can-and-linux-driver.md) | 可移植 C11 核心（`test_firmware_core` **58/58 断言**，Cortex-M4F 交叉编译待 CI 验证）、STM32F407 寄存器级 BSP + bxCAN DBC、Linux `kfifo`/`poll`/`ioctl` 模拟采样驱动与 DT Overlay、`python-can`+`pyserial` 虚拟总线 SIL 测试（`pytest tests/hil_protocol` **28/28 用例 PASS**，被测模块覆盖率 95%；注：该组 **58/58 断言 + 28/28 SIL 用例** 独立于第 4 节 `run_all_verification.py` 的 28 项零依赖单测 + 58 项工程产物审计） |

---

## 7. 完整仓库目录结构

```text
ros2-mobile-robot-handbook/
├── README.md                                     # 中文主手册（含 3 分钟亮点卡、动态仿真 GIF、PCB 与整车 3D 展示）
├── README_EN.md                                  # English Developer Guide（英文技术手册）
├── BENCHMARK.md                                  # 全栈量化基准、SIL 故障注入压测与二维稳定域分析报告
├── LICENSE                                       # MIT 开源许可证
├── RELEASE_NOTES_v1.0.0.md                       # V1.0.0 里程碑发布说明
├── .github/workflows/ci.yml                      # GitHub Actions 自动化 CI 测试流水线
├── package.xml / setup.py / setup.cfg            # 标准 ROS 2 Humble colcon 功能包元数据
├── resource/
│   └── smartcar_bringup                          # ROS 2 ament_index 资源索引标记文件
├── smartcar_bringup/                             # ROS 2 colcon 安装入口包装模块
│   ├── __init__.py                               # 包初始化文件
│   └── entrypoints.py                            # ros2 run 节点入口桥接（兼容 colcon 安装路径）
├── urdf/
│   └── smartcar.urdf                             # 1:1 对应 CAD 坐标的 ROS 2 REP-103 整车 URDF
├── sim/
│   ├── closed_loop_sim.py                        # 2D 差速闭环物理仿真与 GIF/量化曲线生成脚本
│   └── fault_injection_benchmark.py              # SIL 故障注入、参数漂移与 2D 稳定域压测脚本
├── requirements.txt                              # Python 实时运行依赖（离线自检零外部依赖）
├── requirements-dev.txt                          # 开发测试依赖
├── requirements-hil.txt                          # Pytest SIL 虚拟总线测试依赖（python-can/cantools/pyserial）
├── config/
│   └── robot_params.yaml                         # 串口、视觉、控制三节点统一 YAML 参数配置
├── hardware/
│   ├── BOM.csv                                   # 完整工程物料清单（24 项 / 37 件）
│   ├── generate_smartcar_pcb.py                  # 参数化 KiCad 工程生成与严格几何 DRC 校验脚本
│   └── SmartCar_Carrier_V1/
│       ├── SmartCar_Carrier_V1_JLCEDA_Import.zip # 嘉立创 EDA 专业版一键导入工程包
│       ├── smartcar_carrier_v1.kicad_pro         # KiCad 工程文件
│       ├── smartcar_carrier_v1.kicad_sch         # 完整电路原理图
│       ├── smartcar_carrier_v1.kicad_pcb         # 100x70mm 0-DRC 双面已布线 PCB
│       ├── preview_schematic.png                 # 原理图高清渲染图
│       ├── preview_pcb_2d.png                    # 双面 PCB 2D 走线与铺铜高清图
│       └── preview_pcb_board_top.png             # 绿油沉金成品板俯视图
├── mechanical/
│   ├── smartcar_full_assembly.step               # 整车 19 件套 0-干涉 3D 装配总成实体
│   ├── smartcar_full_assembly{_views,_section_views}.png # 整车四视图与 XZ 内部纵剖视图
│   ├── drawings/                                 # ISO A3 1:1 标准 2D 工程图 (.DXF + 蓝图 PNG)
│   ├── ir_4ch_light_shroud.{step,stl}            # 四路红外遮光防串扰护罩（0-DFM 免支撑）
│   ├── ultrasonic_4deg_mount.{step,stl}          # HC-SR04 超声波 +4° 上仰支架（0-DFM 免支撑）
│   ├── camera_25deg_pitch_mount.{step,stl}       # USB 单目摄像头 25° 俯仰支架（0-DFM 免支撑）
│   ├── smartcar_brackets_kit_plate.step          # 三件套合版热床展示 STEP 实体
│   ├── *_views.png                               # 三套结构件四视图高清渲染图
│   └── scripts/                                  # Build123d 3D 建模与 ezdxf 2D 出图源代码
├── mapping/
│   ├── smartcar_3d_scene_map.ply                 # 视觉三维重建彩色点云（2,417 米制体素（合成走廊仿真生成，非实景扫描））
│   └── smartcar_3d_voxel_map.stl                 # 三维体素重建网格模型（10,888 三角面片）
├── firmware/
│   ├── sensor_serial_bridge/
│   │   └── sensor_serial_bridge.ino              # V1.0 下位机 C 固件（TB6612FNG + 双向 XOR 协议 + 看门狗 + ≥60 ms HC-SR04）
│   └── stm32f4_freertos_can/                     # V2.0 STM32F407 + FreeRTOS + bxCAN 固件与可移植 C11 核心
│       ├── core/                                 # crc8 / can_protocol / pid / safety_fsm（宿主与 MCU 共用）
│       ├── target_stm32f4/                       # STM32F407VGT6 寄存器级 BSP + 4 FreeRTOS 任务 + 链接脚本
│       ├── dbc/smartcar_v2.dbc                   # CAN 2.0A (500 kbps) DBC 数据库
│       └── tests/test_firmware_core.c            # 宿主 C11 核心单测与黄金向量导出
├── linux_driver/
│   └── smartcar_sensor_drv/                      # 嵌入式 Linux 字符驱动（kfifo/poll/ioctl/sysfs/Dual MIT/GPL）与 DT Overlay
├── launch/
│   └── smartcar_full_stack.launch.py             # ROS 2 Humble 三节点一键启动 Launch 文件
├── host_qt/
│   └── smartcar_gcs/                             # Qt 6 上位机（2D 场景 / OpenGL 3.3 3D / OpenCV Vision Lab / QTest）
├── models/
│   ├── README.md                                 # ONNX 深度模型契约与哈希校验说明
│   └── onnx_manifest.example.json                # ONNX 模型清单示例
├── src/
│   ├── serial_bridge_node.py                     # UART $SENS/$VEL 双向校验桥接节点（含自检）
│   ├── vision_lane_detector.py                   # OpenCV 单目巡线与红标识别节点（含零依赖自检）
│   ├── vision_cv_pipeline.py                     # live 节点实际使用的 OpenCV 流水线（梯形 ROI/轮廓/按行中心线/HSV 红标）
│   ├── vision_3d_mapper_node.py                  # 单目视觉三维空间重建与点云/体素建图节点（含自检）
│   └── pid_track_avoid_node.py                   # 多模态融合 PID 循迹避障节点（含自检）
├── tools/
│   ├── verify_depth_model.py                     # ONNX 深度模型校验工具
│   └── vision_eval.py                            # 视觉流水线评测 harness（合成/真实帧，口径见 tests/data/vision/README.md）
├── tests/
│   ├── run_all_verification.py                   # 一键全量回归测试与硬件/BOM 完整性审计脚本
│   ├── test_fault_injection_sil.py               # SIL 故障注入、抗毛刺与二维稳定域 pytest（10 用例）
│   ├── test_vision_pipeline.py                   # OpenCV 流水线合成帧 pytest（43 用例，CI vision-tests job）
│   ├── data/vision/README.md                     # 真实视觉采集与标注规范
│   └── hil_protocol/                             # Pytest SIL 虚拟总线测试（18 测试函数，python-can / pyserial / C-Python parity）
└── docs/
    ├── 01-hardware-wiring-and-calibration.md     # 自研双面 PCB 载板设计、接线与标定 SOP
    ├── 02-serial-protocol-and-firmware.md        # 自主下位机固件与双向串口校验协议参考
    ├── 03-ros-pid-control-api-reference.md       # ROS 融合控制接口定义与 PID 现场调参指南
    ├── 04-troubleshooting-and-faq.md             # 软硬件与视觉联调 8 大高频异常排查手册
    ├── 05-embodied-ai-vla-lerobot-notes.md       # 具身智能 RL/ACT/VLA 梳理与 LeRobot 仿真笔记
    ├── 06-vision-perception-guide.md             # 单目视觉巡线、红标识别与置信度回退指南
    ├── 07-mechanical-brackets-and-3d-printing.md # 3D 支架建模、整车 19 件套总成与 URDF 规范
    ├── 08-power-budget-and-bringup-report.md     # 电源树功耗热耗校核与单板 Bring-Up 验收手册
    ├── 09-visual-3d-spatial-mapping.md           # 单目视觉三维空间重建、点云/体素建图与 RViz2 指南
    ├── 10-v2-hardware-power-protection-and-j6-proposal.md # V2.0 电源保护/Buck/J6 防呆改板建议（不改 V1.0）
    ├── 11-stm32-freertos-can-and-linux-driver.md # V2.0 STM32F407 FreeRTOS/CAN、Linux 字符驱动与 Pytest SIL 指南
    ├── csdn-qt-opencv-article.md                 # Qt 6 上位机与 OpenCV 视觉流水线工程复盘长文
    └── assets/                                   # 闭环仿真 GIF、量化对比曲线与三维建图渲染图
```

---

## 8. 作者与配套资源

- **作者**：c
- **GitHub**：[@cc1234-stacky](https://github.com/cc1234-stacky)
- **CSDN 硬件调试长文**：[智能循迹避障小车全流程技术文档：自研双面 PCB 载板、OpenCV 视觉感知与 Linux/ROS 闭环 PID 排障指南](https://blog.csdn.net/husshhssh/article/details/172630502)
- **开源协议**：[MIT License](./LICENSE)
