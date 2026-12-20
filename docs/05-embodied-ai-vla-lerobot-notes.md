# 05. 具身智能拓展学习笔记：从经典 ROS 控制到 RL / ACT / VLA 与 LeRobot 仿真验证

在完成轮式小车「传感器采集 → 串口协议 → Linux/ROS PID 闭环控制」的模块化开发后，为进一步理解现代具身智能（Embodied AI）系统的控制演进，本文档系统梳理了**强化学习运控（RL）**、**动作分块模仿学习（ACT）**与**视觉-语言-动作大模型（VLA，如 OpenVLA / OpenPI）**的核心原理与工程分工，并附带在 Ubuntu 22.04 环境下基于 **LeRobot** 跑通预训练策略仿真验证的标准步骤。

---

## 1. 经典闭环控制与具身智能三大路线对比

| 技术范式 | 代表框架 / 开源项目 | 模型输入 (Observation) | 模型输出 (Action) | 核心机制与工程定位 |
| :--- | :--- | :--- | :--- | :--- |
| **经典模块化闭环控制** | 本项目小车（ROS + PID） | 超声波距离 $d$ + 四路红外循迹位掩码 | 底盘速度 `/cmd_vel` ($v_x, \omega_z$) 及电机 PWM | `20~200 Hz`；物理意义明确、参数易整定、确定性强，常作为真机底层安全包络兜底 |
| **强化学习运控 (RL Locomotion)** | Isaac Gym / Isaac Lab、双足与轮足运动控制 | 本体感知（IMU 角速度、重力投影、关节角度与角速度 $q, \dot{q}$） | 高频关节目标位置增量 $\Delta q$ 或力矩 $\tau$ | `50~500 Hz`；大规模并行物理仿真试错 + Sim-to-Real 域随机化迁移，赋予机器人抗推平衡与复杂地形通行能力（运动“小脑”） |
| **动作分块模仿学习** | **ACT**、Diffusion Policy、**LeRobot** (`aloha` / `pusht`) | 多视角相机 RGB 图像 + 当前关节状态 | 未来 $k$ 步动作序列块（Action Chunk, $a_{t:t+k}$） | `10~50 Hz`；利用 CVAE + Transformer 一次预测整段动作轨迹并做时序指数加权融合（Temporal Ensembling），显著抑制单步复合误差 |
| **视觉-语言-动作模型 (VLA)** | RT-2、**OpenVLA**、**OpenPI ($\pi_0$)** | 多视角图像 + **自然语言任务指令** + 本体状态 | 离散动作 Token 或基于 Flow Matching 的连续动作块 | 融合预训练视觉语言模型（VLM）的开放世界常识推理与物理动作生成，支持跨场景自然语言泛化交互（决策操作“大脑”） |

---

## 2. Ubuntu 22.04 下 LeRobot 仿真环境隔离部署步骤

> [!WARNING]
> **与 ROS 2 共存的环境隔离原则**：ROS 2 Humble 的 `rclpy` 绑定系统原生 `/usr/bin/python3`（Python 3.10）。安装 Miniconda 部署具身智能框架时，**务必执行 `conda config --set auto_activate_base false`**，防止终端默认进入 Conda 环境导致 ROS 2 节点报 `_rclpy_pybind11` 导入错误。

### 步骤 1：安装系统级 MuJoCo / OpenGL 离屏渲染依赖

```bash
sudo apt-get update && sudo apt-get install -y \
    cmake build-essential python3-dev pkg-config \
    libavformat-dev libavcodec-dev libavdevice-dev \
    libavutil-dev libswscale-dev libswresample-dev \
    libegl1-mesa-dev libgl1-mesa-glx libosmesa6-dev
```

### 步骤 2：创建独立 Conda 环境并安装 LeRobot (`pusht` / `aloha`)

```bash
conda create -y -n lerobot python=3.10
conda activate lerobot
conda install -y -c conda-forge ffmpeg=7.1.1

git clone https://github.com/huggingface/lerobot.git
cd lerobot
pip install -e ".[pusht,aloha]"
```

### 步骤 3：最小化物理环境自检

```bash
python -c "import torch, gymnasium as gym, gym_pusht; env = gym.make('gym_pusht/PushT-v0'); obs, _ = env.reset(); print('CUDA:', torch.cuda.is_available(), '| Obs type:', type(obs))"
```

**预期终端输出**：

```text
CUDA: True | Obs type: <class 'numpy.ndarray'>
```

### 步骤 4：运行预训练策略推理并导出评估视频

```bash
# 国内网络环境下建议开启镜像加速，无头终端或 WSL2 指定 EGL/OSMesa 离屏渲染
export HF_ENDPOINT=https://hf-mirror.com
export MUJOCO_GL=egl

lerobot-eval \
    --policy.path=lerobot/diffusion_pusht \
    --env.type=pusht \
    --eval.batch_size=2 \
    --eval.n_episodes=4 \
    --policy.use_amp=false \
    --policy.device=cpu
```

评估完成后，终端输出 `pc_success`（成功率）与 `avg_sum_reward` 指标，并在 `outputs/eval/` 目录下生成 `.mp4` 策略执行回放视频（同理可将 `--env.type` 切换为 `aloha` 验证双臂 `ACT` 策略）。

---

## 3. 具身仿真常见报错速查

1. **`Unknown encoder 'libsvtav1'`**：`pip` 自带的 `ffmpeg` 缺少 AV1 编码器，在 `lerobot` 环境中执行 `conda install -y -c conda-forge ffmpeg=7.1.1` 即可修复。
2. **`GLFWError: X11: The DISPLAY environment variable is missing`**：无图形界面或 WSL2 环境下运行前执行 `export MUJOCO_GL=egl`（有独显）或 `export MUJOCO_GL=osmesa`（纯 CPU）。
