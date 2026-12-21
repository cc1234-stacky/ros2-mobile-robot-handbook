# 09. 单目视觉三维空间建模与稠密点云/体素建图指南

在完成 2D 视觉巡线与红标识别（[06. 视觉感知开发指南](./06-vision-perception-guide.md)）的基础上，本项目进一步构建了**单目视觉三维空间建模子系统（[`src/vision_3d_mapper_node.py`](../src/vision_3d_mapper_node.py)）**，利用小车已安装的 `-25°` 下俯 USB 摄像头、URDF 精确外参与 HC-SR04 超声波测距，将现实物理空间实时重建为**带真实米制尺度的彩色 3D 点云（ROS 2 `PointCloud2` / `.PLY`）、3D 体素网格（`.STL`）及 2D Nav2 占据栅格地图**。

![Visual 3D Spatial Reconstruction](./assets/visual_3d_spatial_reconstruction.png)

---

## 1. 单目视觉如何把现实三维空间重建出来？（核心算法原理）

单目摄像头本身只能采集 2D 像素 $(u, v)$，存在经典的**尺度模糊（Scale Ambiguity）**问题。本系统通过**几何外参 + 多视图三角化 + 超声波绝对尺度锚定**三层管线彻底解决真实世界 3D 建模难题：

```mermaid
flowchart LR
    CAM["USB 单目摄像头\n(640x480, -25° 俯仰)"] --> MODES{"建图后端模式"}
    MODES -->|"模式 A: 轻量 CPU 零权重"| SFM["地面逆透视 IPM\n+ 双视图 ORB 特征三角化"]
    MODES -->|"模式 B: 稠密 AI 深度 (ONNX)"| DNN["Depth Anything V2 / MiDaS\nOpenCV DNN 相对深度图"]
    US["HC-SR04 超声波\n(/ultrasonic/range)"] --> SCALE["在线 EMA 绝对尺度锚定\n(消除单目尺度漂移)"]
    DNN --> SCALE
    ODOM["差速里程计位姿\nPose2D (x, y, yaw)"] --> TF["URDF SE(3) 相机外参\nbase_link -> camera_optical"]
    SFM --> FUSE["全局 2.5 cm 3D 体素哈希融合\n(min_hits 剔除孤立噪点)"]
    SCALE --> FUSE
    TF --> FUSE
    FUSE --> ROS["ROS 2 /mapping/pointcloud\n(RViz2 实时 3D 点云)"]
    FUSE --> PLY["导出彩色点云 .PLY\n& 体素三维网格 .STL"]
```

### 1.1 针孔反投影与 URDF `SE(3)` 精确外参

相机安装位置与 [`urdf/smartcar.urdf`](../urdf/smartcar.urdf) 及 [`smartcar_full_assembly.step`](../mechanical/smartcar_full_assembly.step) 严格一致：镜头光心位于底盘地面系 $\mathbf{t}_{\text{cam}} = [0.044,\ 0.0,\ 0.1446]^T\text{ m}$，俯仰角 $\beta = +25.0^\circ$（向下）。给定任意像素 $(u, v)$ 及相机光轴深度 $Z_c$，其世界系真实 3D 坐标为：

$$\mathbf{P}_{\text{opt}} = Z_c \begin{bmatrix} \frac{u - c_x}{f_x} \\ \frac{v - c_y}{f_y} \\ 1 \end{bmatrix}, \quad \mathbf{P}_{\text{world}} = R_{\text{world}}^{\text{base}}(\psi)\Big(R_y(\beta)\,R_{\text{opt}}^{\text{link}}\,\mathbf{P}_{\text{opt}} + \mathbf{t}_{\text{cam}}\Big) + \begin{bmatrix} x \\ y \\ 0 \end{bmatrix}$$

### 1.2 两种实车 3D 重建模式对比

| 模式 | 运行条件 | 核心算法 | 适用场景 |
| :--- | :--- | :--- | :--- |
| **模式 A（默认零权重 CPU 模式）** | 任意 Ubuntu 电脑 / 树莓派 + 普通 USB 摄像头 | 底部区域执行**地面平面射线求交（IPM）**重建真实路面与赛道；行驶基线 $\ge 4\text{ cm}$ 时提取 **ORB 特征点**并执行**双视图最小二乘中点三角化**（自动剔除视差 $< 1.5^\circ$ 或异面残差 $> 3.5\text{ cm}$ 的误匹配） | 低算力嵌入式板卡 `10 Hz` 实时稀疏/半稠密 3D 建图 |
| **模式 B（ONNX 稠密深度模式）** | 传入 `--depth-model depth_anything_v2_vits.onnx` 或 `midas_v21_small_256.onnx` | 通过 `cv2.dnn.readNetFromONNX`（`256×256` RGB ImageNet 归一化，输出假设为逆深度）推理逐像素相对深度 $D_{\text{rel}}(u, v)$，live 路径采用**地面平面几何自标定**（利用已知相机高度 `0.1446 m` 与俯仰 `+25°` 下俯，在画面底部 `65%~100%` 区域对 `Z_cam / D_rel` 取中位数并做 EMA 平滑；成功标定时更新 `_last_scale_t`，若单帧地面采样不足但在 `10 s` TTL 内沿用上次有效尺度） | 室内走廊、桌面障碍物、墙体与物体的**稠密 3D 空间建模** |

### 1.3 全局 3D 体素哈希融合与导出产物

多帧扫描点云直接叠加会产生百万级冗余点与单帧飞点。本节点维护 `2.5 cm` 分辨率的三维体素哈希表 `VoxelMap3D`，对同一体素内的观测执行坐标与 RGB 增量均值融合，并仅输出命中次数 `hits >= 2` 的稳定体素：

- **彩色 3D 点云产物（合成仿真）**：[`mapping/smartcar_3d_scene_map.ply`](../mapping/smartcar_3d_scene_map.ply)（24 帧合成走廊仿真重建；注：该数字基于旧版理想化合成锚点仿真得到 `RMSE ≈ 5 mm`、尺度误差 `< 0.3%`，*不代表实景 ONNX 模型实测精度*）——可直接拖入 **CloudCompare / MeshLab / Open3D / Blender** 旋转查看。
- **3D 体素表面网格**：[`mapping/smartcar_3d_voxel_map.stl`](../mapping/smartcar_3d_voxel_map.stl)（自动剔除相邻体素内部共面，输出 `10,888` 个表面三角面片，可直接导入 CAD 视图或 3D 引擎查看立体场景）。
- **离线可视化依赖**：运行 `--demo-map` 前需安装 `pip install -r requirements-dev.txt`（含 `matplotlib`）。仓库不包含 ONNX 模型权重，需自行准备并确认输出语义（逆深度 vs 相对深度）与输入尺寸。

---

## 2. 离线自检、演示建图与实车 ROS 2 启动指南

### 2.1 零依赖 5 项 3D 几何与重建自检（含 CI 自动验证）

```bash
python3 src/vision_3d_mapper_node.py --self-test
```

验证内容涵盖：① 中心光轴地面 IPM 射线求交（`0.354 m` 误差 `< 1 mm`）；② 双视图 SfM 墙角三维三角化（`0.000 mm` 代数精度）；③ 超声波绝对尺度锚定；④ `min_hits=2` 体素孤立噪点剔除；⑤ 含噪声多帧走廊 3D 重建精度审计。

### 2.2 一键生成三维重建 `.PLY` 点云、`.STL` 体素模型与 4 联可视化图

```bash
python3 src/vision_3d_mapper_node.py --demo-map
```

### 2.3 Ubuntu + ROS 2 Humble 接真机 USB 摄像头实时扫描建模

```bash
source /opt/ros/humble/setup.bash

# 方式 A：默认 CPU 模式（地面 IPM + ORB 双视图三角化，无需下载权重）
python3 src/vision_3d_mapper_node.py --save-ply mapping/my_room_scan.ply

# 方式 B：启用 ONNX 稠密单目深度模型（如 Depth Anything V2 Small / MiDaS ONNX）
python3 src/vision_3d_mapper_node.py \
  --depth-model models/depth_anything_v2_vits.onnx \
  --save-ply mapping/my_room_dense.ply

# 另开终端打开 RViz2 -> Fixed Frame 选 odom -> Add -> PointCloud2 -> Topic 选 /mapping/pointcloud
rviz2
```

> [!TIP]
> **后续硬件升级路线**：若未来需要毫米级高精度大规模室内 SLAM，可直接将 USB 单目摄像头无缝升级为 **Intel RealSense D435i** 或 **奥比中光 Astra RGB-D 深度相机**，并直接复用本节点的 `SE(3)` 外参标定、`VoxelMap3D` 体素融合与 `.PLY`/`.STL`/Nav2 占据栅格输出管线（或无缝对接 `RTAB-Map` / `ORB-SLAM3`）。
