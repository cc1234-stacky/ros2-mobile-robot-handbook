# 03. 上位机 Linux / ROS 闭环控制接口与 PID 整定指南

本文档定义了小车上位机控制节点 `pid_track_avoid_node` 的软件接口规范（Topics & Parameters）、三级安全避障速度方程，以及实验室赛道现场的 PID 参数三步整定方法。

---

## 1. 节点功能概述

- **节点名称**：`pid_track_avoid_node`
- **代码路径**：[`src/pid_track_avoid_node.py`](../src/pid_track_avoid_node.py)
- **核心职责**：
  1. 对超声波原始测距序列执行**滑动窗口中值滤波（5 帧）**，滤除声波漫反射引起的偶发跳变毛刺；
  2. 将 4 路红外对管状态位掩码映射为横向偏航误差 $e(t)$，通过离散位置式 PID 计算转向角速度 $\omega_z$；
  3. 根据前方滤波后障碍物距离 $d$ 动态约束线速度包络（正常巡航 / 线性比例减速 / 紧急刹停），以 `20 Hz` 频率输出标准 `geometry_msgs/msg/Twist` 速度指令。

---

## 2. ROS 话题接口定义（Topics）

### 2.1 订阅话题（Subscribed Topics）

| 话题名称 | 消息类型 | QoS 策略 | 数据有效域与编码约定 |
| :--- | :--- | :--- | :--- |
| `/ultrasonic/range` | `sensor_msgs/msg/Range` | `Reliable`, Depth=10 | `msg.range` 单位为米（`m`）；超出 `[0.02, 4.00]` 量程的无效采样帧将被自动过滤 |
| `/ir/line_mask` | `std_msgs/msg/UInt8` | `Reliable`, Depth=10 | 低 4 位有效（`0x00 ~ 0x0F`），`1` 代表对应探头检测到黑色引导线：<br>`bit3`=左外 (`-3.0`)，`bit2`=左内 (`-1.0`)，`bit1`=右内 (`+1.0`)，`bit0`=右外 (`+3.0`) |
| `/vision/lane_offset` | `geometry_msgs/msg/Vector3` | `Reliable`, Depth=10 | `x` 为单目视觉归一化赛道前瞻偏差 `[-1.0, +1.0]`，`y` 为视觉帧置信度 `[0.0, 1.0]` |
| `/vision/target_flag` | `std_msgs/msg/Bool` | `Reliable`, Depth=10 | 视觉 ROI 检测到红色停车/标靶标识时为 `True`，触发安全停车 |

### 2.2 发布话题（Published Topics）

| 话题名称 | 消息类型 | 发布频率 | 字段物理含义 |
| :--- | :--- | :---: | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `20 Hz` | `linear.x`：前向线速度（`m/s`，取值范围 `[0.0, base_speed_mps]`）<br>`angular.z`：偏航转向角速度（`rad/s`，遵循右手定则：**左转为正，右转为负**） |

---

## 3. 配置参数说明（YAML Schema）

配置文件位于 [`config/robot_params.yaml`](../config/robot_params.yaml)，各参数定义与推荐整定范围如下：

| 参数名 | 类型 | 默认值 | 单位 | 参数作用与工程取值建议 |
| :--- | :---: | :---: | :---: | :--- |
| `base_speed_mps` | `double` | `0.25` | `m/s` | 无障碍物时的基准巡航线速度；初次调参建议设为 `0.15` |
| `max_angular_radps` | `double` | `1.20` | `rad/s` | 最大转向角速度限幅，防止急弯内侧轮反转打滑 |
| `kp` | `double` | `0.45` | - | PID 比例系数，决定偏离黑线后的回正响应强度 |
| `ki` | `double` | `0.00` | - | PID 积分系数，常规赛道保持 `0.0` 即可，避免弯道积分饱和 |
| `kd` | `double` | `0.12` | - | PID 微分系数，提供转向阻尼，抑制出弯后在黑线两侧来回摆头 |
| `slowdown_distance_m` | `double` | `0.50` | `m` | 进入线性减速区的预警距离阈值（须大于 `safe_stop_distance_m`） |
| `safe_stop_distance_m` | `double` | `0.18` | `m` | 触发紧急刹停的安全距离阈值 |
| `median_window_size` | `int` | `5` | 帧 | 超声测距滑动中值滤波窗口大小（推荐奇数 `3` 或 `5`） |
| `vision_fusion_weight` | `double` | `0.35` | - | 视觉前瞻偏差与红外偏差的加权融合系数（取值 `[0.0, 1.0]`；设为 `0.0` 可切为纯红外模式） |
| `vision_min_confidence` | `double` | `0.60` | - | 视觉置信度下限阈值；低于此值时自动安全回退至四路红外循迹 |
| `input_timeout_s` | `double` | `0.30` | `s` | 超声或红外输入超过该时间未更新时 fail-safe 停车 |
| `line_loss_timeout_s` | `double` | `0.50` | `s` | 四路红外持续 `mask == 0` 超过该时间则停车 |
| `invalid_range_degrade_samples` | `int` | `3` | 帧 | 连续无效超声读数达该帧数后进入蠕行速度 |
| `invalid_range_stop_samples` | `int` | `20` | 帧 | 连续无效超声读数达该帧数（约 `1 s @ 20 Hz`）后停车 |
| `invalid_range_creep_ratio` | `double` | `0.30` | - | 蠕行阶段目标距离在 `[safe_stop, slowdown]` 区间内的比例 |
| `vision_clear_samples` | `int` | `3` | 帧 | 红标停车锁存后需连续收到明确 `False` 的帧数方可解除 |

---

## 4. 横向误差解算与三级安全避障状态机

### 4.1 四路红外加权误差与脱线记忆

设被触发（检测到黑线）的红外通道权重集合为 $W_{\text{active}} \subseteq \{-3.0, -1.0, +1.0, +3.0\}$：
- 当 `0110`（左右内侧同时压线）时，均值误差 $e(t) = 0.0$，小车保持直行；
- 当 `0010`（仅右内侧压线，说明黑线偏右、车身偏左）时，$e(t) = +1.0$，PID 输出负向角速度控制小车向右纠偏；
- **脱线记忆保护**：在直角急弯处若短暂出现 `0000`（四路均未压线），控制器自动保持上一帧有效误差 `last_valid_error` 的转向极性继续寻线，防止小车在弯心失去转向力矩而直接冲出赛道。
- **视觉前瞻融合与降级回退**：当单目视觉节点发布的置信度 $c \ge 0.60$ 时，融合横向误差 $e_{\text{fused}} = (1 - w)\cdot e_{\text{IR}} + w\cdot (3.0 \cdot \text{offset}_{\text{vision}})$（默认 $w = 0.35$），使小车在入弯前提前预打方向；若因逆光过曝导致 $c < 0.60$，自动回退至纯红外偏差 $e_{\text{IR}}$。详见 [06. 视觉感知系统开发指南](./06-vision-perception-guide.md)。

### 4.2 三级安全避障速度包络方程

设中值滤波后的前方障碍物距离为 $d$，刹停阈值为 $d_{\text{stop}}$，减速阈值为 $d_{\text{slow}}$，基准线速度为 $v_0$，则指令线速度 $v_{\text{cmd}}$ 为：

$$
v_{\text{cmd}}(d) =
\begin{cases}
v_0, & d \ge d_{\text{slow}} \\
v_0 \cdot \dfrac{d - d_{\text{stop}}}{d_{\text{slow}} - d_{\text{stop}}}, & d_{\text{stop}} < d < d_{\text{slow}} \\
0, & d \le d_{\text{stop}}
\end{cases}
$$

当 $d \le d_{\text{stop}}$ 时，节点同步将转向角速度 `angular.z` 清零，防止小车贴近障碍物时原地甩尾发生刮擦。

---

## 5. 赛道现场 PID 参数三步整定 SOP

1. **第一步：低速纯比例整定（置 `ki = 0.0, kd = 0.0, base_speed_mps = 0.15`）**
   - 将 `kp` 从 `0.20` 起按 `0.05` 步长逐步上调；
   - 直至小车能够顺利拐过赛道最小半径弯道而不脱线，且出弯进入直道时出现 2~3 次轻微左右摆动，记录此时的临界比例增益 `kp`。
2. **第二步：加入微分阻尼抑制摆头（整定 `kd`）**
   - 固定 `kp`，将 `kd` 从 `0.04` 逐步上调至 `0.15`；
   - 当出弯后车身能一次平稳归中、不再出现“画龙”振荡时停止上调（若电机发出高频抖动声，说明 `kd` 过大放大了离散量化噪声，需下调约 `20%`）。
3. **第三步：提速复核与避障联调**
   - 将 `base_speed_mps` 提升至目标巡航速度 `0.25 m/s`；
   - 在直道中央放置纸箱障碍物，实测小车是否在约 `50 cm` 处开始平滑减速，并在 `18 cm ± 2 cm` 处稳稳刹停且蜂鸣器持续鸣响。
