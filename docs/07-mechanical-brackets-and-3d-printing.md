# 07. 3D 可打印机械结构支架设计与 FDM 制造规范（Build123d / STEP / STL）

为了实现「**电控自研 PCB + 光学/声学结构固定 + 视觉/ROS 闭环**」的机电一体化交付，本项目基于开源参数化实体建模引擎 **Build123d (OpenCASCADE B-Rep 内核)** 自主设计了 3 套与本小车传感器尺寸严格匹配的 **3D 可打印结构支架**。全部模型导出为工业标准 **ISO-10303-21 `.STEP`** 实体与 **水密流形 `.STL`** 网格，并通过 OpenCASCADE 几何拓扑与 **FDM 3D 打印 DFM 可制造性自动审计（0 缺陷、免支撑一体成型）**。

---

## 1. 支架套件总览与 OpenCASCADE B-Rep / FDM DFM 实测报告

| 结构件名称 | 解决的真机痛点 | 外形尺寸 `X × Y × Z` (mm) | B-Rep 实体体积 (mm³) | 最小实测壁厚 (`≥ 1.2 mm`) | 超 `45°` 悬垂占比 (`≤ 5%`) | 尖锐薄边 (`< 35°`) | 下载与源码 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **四路红外遮光防串扰护罩**<br>(`ir_4ch_light_shroud`) | 消除窗边强光直射饱和与相邻通道红外光串扰 | `94.8 × 22.8 × 14.6` | `12,497.50` | `2.00 mm` (PASS) | `0.46%` (PASS) | `0` (PASS) | [STEP](../mechanical/ir_4ch_light_shroud.step) · [STL](../mechanical/ir_4ch_light_shroud.stl) · [Script](../mechanical/scripts/build_ir_shroud.py) |
| **HC-SR04 超声波 `+4°` 上仰支架**<br>(`ultrasonic_4deg_mount`) | 探头机械固定 `+4°` 上仰，抑制低矮底盘地面瓷砖缝误反射 | `62.0 × 22.10 × 30.16` | `10,417.55` | `3.60 mm` (PASS) | `1.87%` (PASS) | `0` (PASS) | [STEP](../mechanical/ultrasonic_4deg_mount.step) · [STL](../mechanical/ultrasonic_4deg_mount.stl) · [Script](../mechanical/scripts/build_ultrasonic_mount.py) |
| **USB 摄像头 `25°` 俯仰前瞻支架**<br>(`camera_25deg_pitch_mount`) | 锁定最佳 `25°` 下俯光学倾角，适配 `38×38 mm` UVC 视觉模组 | `64.0 × 34.0 × 51.49` | `16,937.47` | `3.38 mm` (PASS) | `1.80%` (PASS) | `0` (PASS) | [STEP](../mechanical/camera_25deg_pitch_mount.step) · [STL](../mechanical/camera_25deg_pitch_mount.stl) · [Script](../mechanical/scripts/build_camera_mount.py) |

- **三件套合版预览实体（同铺热床 `Z=0`，总占板 `237.4 × 34.0 × 51.49 mm`，总实体体积 `39,852.53 mm³`）**：[`mechanical/smartcar_brackets_kit_plate.step`](../mechanical/smartcar_brackets_kit_plate.step)
- **网格拓扑审计**：全部 3 份 `.STL` 均满足 `boundary_half_edges = 0`、`non_manifold_half_edges = 0`、`is_watertight = True`，可直接拖入 Bambu Studio / PrusaSlicer / Cura 切片打印。

---

## 2. 三套结构件工程设计细节与四视图

### 2.1 四路红外遮光防串扰护罩（`ir_4ch_light_shroud`）

![IR 4-Channel Light Shroud 4-View](../mechanical/ir_4ch_light_shroud_views.png)

- **适配对象**：标准 4 路光电反射红外循迹模块 PCB（`68 × 18 mm`，探头中心距 `16.0 mm`）。
- **核心结构设计**：
  - 内部划分 4 个独立光学暗室（单室 `14.0 × 18.0 mm`），通道间设置 `2.0 mm` 实体隔光筋板，有效抑制邻道发射管杂散光串扰（实际隔离效果仍受离地间隙与地面漫反射影响）。
  - `12.0 mm` 下垂遮光裙边配合车底安装高度，将探头周围环境漫反射光大幅衰减，显著提升窗边日光下的循迹稳定性（对应 [04. 故障排查手册](./04-troubleshooting-and-faq.md) 问题 2）。
  - 顶面预留 `4 × Ø6.0 mm` 电位器调试孔（无需拆壳即可用十字螺丝刀微调阈值）与后端 `18.0 × 6.0 mm` 排线出线槽；两侧 `M3` 安装耳孔距 `82.8 mm`（`Ø3.4 mm` 过孔）。
- **打印摆放**：顶板朝下平贴热床（`Z = 0`），裙边向上生长，**全程免支撑**。

### 2.2 HC-SR04 超声波 `+4°` 上仰支架（`ultrasonic_4deg_mount`）

![HC-SR04 Ultrasonic +4 deg Mount 4-View](../mechanical/ultrasonic_4deg_mount_views.png)

- **适配对象**：标准 HC-SR04 超声波模块（双探头外径 `Ø16.0 mm`、中心距 `26.0 mm`）。
- **核心结构设计**：
  - 前面板相对底面严格构建 **`+4.0°` 上仰角**，消除近距离地面砖缝/浅色压条产生的虚假近距回波（对应 [01. 硬件手册](./01-hardware-wiring-and-calibration.md) 与 [04. 故障排查手册](./04-troubleshooting-and-faq.md) 问题 4）。
  - 双探头定位孔为 `Ø16.6 mm`（单边 `+0.3 mm` FDM 装配补偿），顶部预留 `10.0 × 4.6 mm` 晶振（HC-49S 4 MHz）避让缺口，底部紧贴底板顶面开设 `11.5 × 4.2 mm` 四针排母过孔。
  - 两侧设置 `4.0 mm` 宽梯形加强肋（与面板外缘齐平，距探头孔边缘保持 `3.7 mm` 安全实心壁厚），底板开设 `2 × M3`（`Ø3.4 mm`，孔距 `34.0 mm`）无遮挡固定孔。
- **打印摆放**：底板平放于热床（`Z = 0`），**全程免支撑**。

### 2.3 USB 单目摄像头 `25°` 俯仰前瞻支架（`camera_25deg_pitch_mount`）

![USB Camera 25 deg Pitch Mount 4-View](../mechanical/camera_25deg_pitch_mount_views.png)

- **适配对象**：标准 `38 × 38 mm` UVC 单目 USB 摄像头模组（`28 × 28 mm` 四孔 `M2.5` 孔距，M12 镜头筒）。
- **核心结构设计**：
  - 镜头安装面板抬高 `29.0 mm` 并精确固定 **`-25.0°` 下俯倾角**，确保画面底部 `40%` ROI 稳定覆盖车前 `15 ~ 45 cm` 弯道前瞻区间（与 [06. 视觉感知开发指南](./06-vision-perception-guide.md) 参数完全一致）。
  - 中央开设 `Ø17.0 mm` M12 镜头让位孔与垂直面板的 `4 × Ø2.7 mm`（`M2.5`）固定孔；两侧 `4.0 mm` 实体立柱与面板正面、顶面及外侧齐平熔接，最小外角 `90.0°`、最大悬垂角仅 `25°`（远低于 `45°` FDM 自支撑极限）。
  - 后部横梁集成 `12.0 × 5.6 mm` USB 线缆走线卡槽，底板两侧宽耳开设 `2 × M3`（`Ø3.4 mm`，孔距 `54.0 mm`）外置固定孔，支持螺丝刀垂直无干涉锁紧。
- **打印摆放**：底板平放于热床（`Z = 0`），**全程免支撑**。

---

## 3. FDM 3D 打印推荐切片参数与紧固件清单

### 3.1 推荐切片参数（Bambu Studio / PrusaSlicer / Cura）

| 参数项 | 推荐值 | 说明 |
| :--- | :--- | :--- |
| **推荐耗材** | **哑光黑色 PLA** 或 **PETG** | 红外遮光护罩强烈建议使用**黑色/深灰色不透光耗材**，避免白色半透明耗材透光 |
| **喷嘴直径 / 层高** | `0.4 mm` 喷嘴 / `0.20 mm` 层高 | 兼顾打印效率与 M3 / 探头孔位圆度精度 |
| **壁厚（Perimeters）** | `3` 层外壳（约 `1.2 mm`） | 保证 M3 锁紧处抗压刚度与悬垂面光滑度 |
| **内部填充（Infill）** | `20%` Gyroid（螺旋体）或 Grid | 三件总耗材仅约 **`30 ~ 35 g`**，单盘打印耗时约 `1.2 ~ 1.8 h` |
| **支撑结构（Supports）** | **关闭（None / 免支撑）** | 三件均按 `≤ 45°` 自支撑法则建模，拆件即装 |

### 3.2 装配标准紧固件清单

| 装配部位 | 紧固件规格 | 数量 | 备注 |
| :--- | :--- | :---: | :--- |
| 红外遮光罩 / 超声支架 / 视觉支架 → 车架底板 | `M3 × 10 mm` 圆头螺丝 + `M3` 防松螺母 | `6 套` | 过孔已按 `Ø3.4 mm` 预留公差 |
| `38 × 38 mm` UVC 摄像头模组 → 视觉支架面板 | `M2.5 × 8 mm` 螺丝 + `M2.5` 尼龙垫片/螺母 | `4 套` | 建议加装 `1 mm` 尼龙垫片保护摄像头 PCB 背面走线 |

---

## 4. 参数化复现与二次修改

所有支架均以纯 Python 参数化脚本保存于 [`mechanical/scripts/`](../mechanical/scripts/)，可根据你的底盘孔距或镜头高度直接调整顶部常量后重新生成 `.STEP` / `.STL`：

```bash
# 在已安装 build123d 的 Python 环境中运行，例如修改俯仰角或底板孔距：
python3 mechanical/scripts/build_ir_shroud.py
python3 mechanical/scripts/build_ultrasonic_mount.py
python3 mechanical/scripts/build_camera_mount.py
```

如需在 SolidWorks / Fusion 360 / FreeCAD 中做进一步曲面二次加工，请直接导入无损 B-Rep 实体 `.STEP` 文件而非三角网格 `.STL`。

---

## 5. 整车 19 件套 3D 装配总成与 ROS 2 URDF 坐标同步

为验证双层车架、铜柱堆叠、电机轮系、自研 PCB 与 3 套传感器支架之间的真实装配间隙与光学视野无遮挡，项目进一步在 [`build_full_assembly.py`](../mechanical/scripts/build_full_assembly.py) 中直接导入上述 3 份 `.STEP` 实体构建了 **19 件套整车装配总成（[`smartcar_full_assembly.step`](../mechanical/smartcar_full_assembly.step)）**，并通过 OpenCASCADE 全量干涉与拓扑连通性审计：

- **包络尺寸**：`180.0 × 171.0 × 163.5 mm`（总实体体积 `495,250.18 mm³`，质心 `[-0.51, -0.01, 52.23] mm`，低重心横向居中）。
- **干涉与装配连通审计**：全量检验 `19` 个实体共 `171 / 171` 实体对 → **`0` 碰撞干涉（`max_interference = 0.0 mm³`）**、**`22` 处精确面接触**、**`1` 个连通装配体（`0` 悬浮散件）**。
- **光学视线与离地间隙验证**：红外遮光罩底缘离地 `13.4 mm`；摄像头镜头中心位于 `X = +44.0 mm, Z = 144.6 mm`，以 `-25°` 下俯视角在超声支架上方保留 `17.2 mm` 垂直视线裕量，精准覆扫车前 `15 ~ 45 cm` 弯道区域。

| 整车 19 件套四视图渲染 | 整车 XZ 中心纵剖视图（内部电池/铜柱/PCB/视野间隙检查） |
| :---: | :---: |
| ![SmartCar Full Assembly 4-View](../mechanical/smartcar_full_assembly_views.png) | ![SmartCar Full Assembly XZ Cross-Section](../mechanical/smartcar_full_assembly_section_views.png) |

同时，所有零部件坐标与倾角已 1:1 映射为标准 ROS 2 REP-103 机器人描述文件 **[`urdf/smartcar.urdf`](../urdf/smartcar.urdf)**（含 `base_footprint → base_link → left/right_wheel_link / ir_array_link / ultrasonic_link / camera_link → camera_optical_frame` 完整 TF 树），可在 Ubuntu + ROS 2 Humble 中直接加载至 RViz2 可视化：

```bash
source /opt/ros/humble/setup.bash
ros2 run robot_state_publisher robot_state_publisher urdf/smartcar.urdf
rviz2
```

---

## 6. 标准 2D 机械工程三视图与公差图纸（`.DXF`）

面向结构工程师评审与加工/打印交底，项目基于 `ezdxf` 同步生成了 **ISO A3 图幅、1:1 比例的标准 2D 工程图纸**（含轮廓线、虚线隐藏结构、红色中心线、孔距/仰角尺寸箭头、`ISO 2768-m / FDM ±0.20 mm` 公差注释与标题栏）：

- **可编辑 AutoCAD / QCAD 源文件**：[`mechanical/drawings/smartcar_brackets_engineering_drawing.dxf`](../mechanical/drawings/smartcar_brackets_engineering_drawing.dxf)
- **参数化出图源码**：[`mechanical/scripts/generate_2d_drawings.py`](../mechanical/scripts/generate_2d_drawings.py)

![SmartCar 2D Engineering Drawing](../mechanical/drawings/smartcar_brackets_engineering_drawing.png)
