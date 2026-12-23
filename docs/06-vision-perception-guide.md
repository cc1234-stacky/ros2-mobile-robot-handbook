# 06. 视觉感知系统开发指南（USB 单目摄像头 + OpenCV + 多模态融合）

为弥补纯红外循迹「贴地视野短、急弯响应滞后、无法识别前方标志物」的天然局限，本系统在上位机（Ubuntu Linux + ROS 2）新增了**单目视觉感知子系统（`vision_lane_detector`）**，实现弯道前瞻循迹偏差解算、红色停止/目标标靶检测，并与四路红外阵列形成**基于置信度的多模态互补融合**。

---

## 1. 视觉感知与多模态融合架构

```mermaid
flowchart LR
    CAM["USB 单目摄像头\n(640x480 @ 30fps MJPG)"] --> ROI["底部 40% 梯形 ROI\n(近宽远窄, 贴合地面透视)"]
    ROI --> GRAY["灰度化 + 高斯滤波\n(5x5 GaussianBlur)"]
    ROI --> HSV["HSV 红色双区间掩码\n+ 轮廓面积/长宽比过滤"]
    GRAY --> BIN["反相二值化 (固定/Otsu/自适应)\n+ 形态学开运算"]
    BIN --> CNT["轮廓过滤 (面积 + 长宽比带)\n剔除近方形阴影块"]
    CNT --> FIT["fitLine 中心线拟合\n(失败时回退保留轮廓质心)"]
    FIT -->|/vision/lane_offset\n(offset, confidence)| FUSE["多模态融合控制节点\npid_track_avoid_node"]
    HSV -->|/vision/target_flag\n(Bool)| FUSE
    IR["自研载板四路红外阵列\n/ir/line_mask"] --> FUSE
```

图像处理流水线实现于 [`src/vision_cv_pipeline.py`](../src/vision_cv_pipeline.py)（纯 OpenCV + NumPy、无 ROS 依赖），`vision_lane_detector` 节点只负责摄像头与话题发布。Canny 边缘在流水线中仅作诊断/stage 图输出，不参与车道决策。模板匹配（`detect_template`）是红标的备选回退路径，目前 live 节点未传入模板，尚未在真机上启用。

### 为什么采用「视觉前瞻 + 红外贴地兜底」？

| 感知模态 | 探测视野 | 核心优势 | 典型短板 | 系统分工 |
| :--- | :--- | :--- | :--- | :--- |
| **USB 单目视觉（OpenCV）** | 小车前方 `15 ~ 50 cm` | 具备弯道**前瞻视野（Look-ahead）**，可提前入弯减速与打角；支持颜色/标靶语义识别 | 强逆光、地板镜面反光时易发生阈值漂移 | 提供弯道前瞻偏移量 `offset` 与红标停车触发 |
| **四路贴地红外阵列** | 小车底部 `8 ~ 12 mm` | 毫秒级零延迟硬件响应，不受视野遮挡影响 | 只能看到车底当前位置，高速入急弯易冲出 | 作为底盘零延迟基准闭环与视觉失效时的安全兜底 |

---

## 2. 摄像头机械安装与光学标定建议

1. **安装位置与倾角**：将 `38 × 38 mm` USB 单目摄像头安装于本项目配套的 **[`25°` 下俯 3D 打印支架](../mechanical/camera_25deg_pitch_mount.step)**（免支撑 FDM 切片文件 [`camera_25deg_pitch_mount.stl`](../mechanical/camera_25deg_pitch_mount.stl)，详见 [07. 机械支架手册](./07-mechanical-brackets-and-3d-printing.md)），镜头中心轴线与小车纵向中心线对齐，使画面底部 `40%` 区域稳定覆盖小车前方 `15 ~ 45 cm` 的赛道。
2. **格式与曝光配置**：
   - 在 Ubuntu Linux 上通过 `V4L2` 强制开启 **`MJPG` 硬件压缩格式**（避免未压缩 YUYV 占满 USB 2.0 带宽导致帧率跌至 `5 FPS`）。
   - 若室内存在窗户强光变化，建议使用 `v4l2-ctl` 锁定手动曝光与白平衡：
     ```bash
     v4l2-ctl -d /dev/video0 --set-ctrl=auto_exposure=1
     v4l2-ctl -d /dev/video0 --set-ctrl=exposure_time_absolute=150
     ```

---

## 3. 核心算法与 ROS 2 话题规范

- **节点名称**：`vision_lane_detector`
- **源码路径**：[`src/vision_lane_detector.py`](../src/vision_lane_detector.py)（节点）+ [`src/vision_cv_pipeline.py`](../src/vision_cv_pipeline.py)（OpenCV 流水线）

### 3.1 发布话题（Published Topics）

| 话题名称 | 消息类型 | 频率 | 字段说明 |
| :--- | :--- | :---: | :--- |
| `/vision/lane_offset` | `geometry_msgs/msg/Vector3` | `20 Hz` | `x`：归一化横向赛道偏差 `[-1.0, +1.0]`（左偏为负，右偏为正）<br>`y`：当前帧置信度 `[0.0, 1.0]`（基于有效黑线像素面积占比评估） |
| `/vision/target_flag` | `std_msgs/msg/Bool` | `20 Hz` | HSV 双区间红色轮廓面积 `≥ 0.5%` ROI 且包围盒长宽比 `≤ 3` 时输出 `True`，触发控制节点安全停车（旧版「红色像素占比 ≥ 5%」口径已废弃） |

### 3.2 视觉-红外置信度融合与自动回退策略

控制节点 `pid_track_avoid_node` 订阅 `/vision/lane_offset` 后，根据视觉置信度 $c$ 与阈值 $c_{\min} = 0.60$ 动态决定融合权重：

$$
e_{\text{fused}} =
\begin{cases}
(1 - w) \cdot e_{\text{IR}} + w \cdot (3.0 \cdot \text{offset}_{\text{vision}}), & c \ge c_{\min} \\
e_{\text{IR}}, & c < c_{\min} \text{（自动安全回退至纯红外循迹）}
\end{cases}
$$

其中默认融合权重 $w = 0.35$（可在 [`config/robot_params.yaml`](../config/robot_params.yaml) 中调整 `vision_fusion_weight`）。当赛道出现大面积强光过曝（黑线像素占比 `< 3%`）或大片阴影遮挡（占比 `> 45%`）时，视觉节点自动输出低置信度 `0.15`，控制节点无缝切回四路红外闭环，确保小车不乱打方向。

---

## 4. 离线自检与真机验证步骤

### 步骤 1：运行视觉感知离线自检（无需摄像头与 OpenCV）

注意口径：`--self-test` 测的是零依赖的旧版 `VisionLaneProcessor`（4 场景），不覆盖 live 节点实际使用的 OpenCV 流水线。`vision_cv_pipeline.py` 由合成帧 pytest 覆盖（`python -m pytest tests/test_vision_pipeline.py`，需 `opencv-python-headless`），合成数据只验证流水线行为，不代表真实摄像头精度；真实帧评测见 `tools/vision_eval.py` 与 `tests/data/vision/README.md`。

```bash
python3 src/vision_lane_detector.py --self-test
```

**预期终端输出**：

```text
[VISION SELF-TEST] Running 4 perception verification scenarios...
  [PASS] Case 1 (Centered Lane)             -> offset = +0.000, conf = 0.95, target = False
  [PASS] Case 2 (Right Curve Look-Ahead)    -> offset = +0.508, conf = 0.95, target = False
  [PASS] Case 3 (Glare / Fallback Trigger)  -> offset = +0.000, conf = 0.15, target = False
  [PASS] Case 4 (Red Target Marker)         -> offset = +0.000, conf = 0.95, target = True
[VISION SELF-TEST] All 4/4 vision verification scenarios passed successfully.
```

### 步骤 2：Ubuntu 真机连接 USB 摄像头启动节点

```bash
# 1. 确认系统已识别摄像头节点
ls -l /dev/video*

# 2. 启动 ROS 2 视觉感知节点
source /opt/ros/humble/setup.bash
python3 src/vision_lane_detector.py --ros-args --params-file config/robot_params.yaml

# 3. 另开终端实时观测输出的视觉偏差与置信度
ros2 topic echo /vision/lane_offset
```

若遇到 `/dev/video0` 权限不足、帧率卡顿或室内光线过曝问题，请查阅 [04. 小车真机与视觉联调常见故障排查手册](./04-troubleshooting-and-faq.md) 中的问题 7 与问题 8。
