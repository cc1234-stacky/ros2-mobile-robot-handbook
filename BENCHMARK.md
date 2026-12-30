# SmartCar 全栈工程量化基准与 SIL 故障注入压测报告（`BENCHMARK.md`）

本报告汇总本仓库全部可复现的定量基准测试、**软件在环（SIL）故障注入压测**与**参数漂移稳定域扫描**结果，所有数据均由仓库内脚本直接驱动真实生产代码（[`src/pid_track_avoid_node.py`](./src/pid_track_avoid_node.py) 中的 `TrackAvoidController`、[`src/vision_cv_pipeline.py`](./src/vision_cv_pipeline.py) 与 V2.0 STM32 C11/CAN 核心）在 20 Hz 闭环下实跑生成。

> **口径边界声明**：本报告中的闭环控制、故障注入与 3D 重建误差均来自**物理运动学/合成场景 SIL 仿真**，用于验证控制律鲁棒性、故障降级状态机与物理边界；**不替代实车跑道与实机硬件台架实测**。

---

## 1. 闭环循迹与避障基线对比（纯红外 PID vs. 视觉前瞻融合）

在 `R_min = 0.26 m` 紧弯 S 型赛道、20 Hz 控制周期、`config/robot_params.yaml` 默认参数（`v=0.25 m/s, kp=0.45, kd=0.12, w_vis=0.35`）与 1 帧（50 ms）串口延迟条件下（[`sim/closed_loop_sim.py`](./sim/closed_loop_sim.py)）：

| 控制方案 | 横向跟踪 RMSE | 最大过弯超调量 | 相对改善（RMSE / 峰值） | 强光回退与避障 |
| :--- | :---: | :---: | :---: | :--- |
| **Pure IR PID**（纯四路红外） | `8.02 mm` | `17.19 mm` | Baseline | 仅贴地响应，无前瞻 |
| **Vision + IR Fusion**（视觉前瞻融合） | **`6.74 mm`** | **`12.69 mm`** | **`-15.9%` / `-26.2%`** | 强光自动回退纯红外；5 帧中值过滤 5 cm 毛刺 |

---

## 2. 硬核 SIL 故障注入、参数漂移与稳定域压测（[`sim/fault_injection_benchmark.py`](./sim/fault_injection_benchmark.py)）

![SIL Fault-Injection & Stability Envelope Benchmark](./docs/assets/sil_fault_injection_benchmark.png)

### 2.1 六大典型故障工况 + 极端欠压物理极限（Fail-Safe）量化表

| 工况名称 | 注入故障 / 边界扰动 | 完赛 | 横向 RMSE | 峰值误差 | P95 误差 | 转向饱和占比 | 丢帧 / 误急停 | 工程结论 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `nominal_fusion` | 正常融合 + 50 ms UART 延迟 | PASS | **`6.74 mm`** | `12.69 mm` | `11.93 mm` | `8.1%` | `0 / 0` | 基准稳态性能 |
| `uart_drop_jitter` | **20% `$SENS` 随机丢帧（ZOH）+ 150 ms 弯心延迟突刺** | PASS | **`6.60 mm`** | `10.75 mm` | `10.53 mm` | `8.7%` | `20 / 0` | 丢帧 + 延迟突刺下零失稳、零误刹 |
| `actuator_sat_deadzone` | **转向饱和 `±1.00 rad/s` + 机械死区 `0.05 rad/s` + 响应退化 `α=0.22`** | PASS | **`8.28 mm`** | `16.79 mm` | `15.27 mm` | `17.2%` | `0 / 0` | 饱和占比翻倍仍稳定完赛 |
| `param_drift_asymmetry` | **转向增益 `+25%` + 左右轮偏置 `+0.12 rad/s` + 速度跌落 `-20%`** | PASS | **`4.09 mm`** | `9.71 mm` | `9.26 mm` | `12.0%` | `0 / 0` | 闭环有效抑制不对称偏航漂移 |
| `vision_blackout_adversarial` | **1.5 s 视觉黑屏 + 1.5 s 对抗满幅偏置（`±1.0 @ conf=0.45`）** | PASS | **`6.48 mm`** | `11.72 mm` | `10.63 mm` | `10.7%` | `0 / 0` | 低置信度严格隔离，无缝回退纯红外 |
| `combined_worst_case` | **15% 丢帧 + 100 ms 突刺 + 饱和/死区 + 增益偏置 + 视觉黑屏 + 2 帧超声毛刺** | PASS | **`8.20 mm`** | `21.46 mm` | `19.58 mm` | `15.4%` | `19 / 0` | 多重复合故障下完整存活、0 误急停 |
| `severe_brownout_failsafe` | **极端欠压饱和 `±0.65 rad/s`（低于弯道物理极限 `v/R_min = 0.96 rad/s`）** | Fail-Safe Stop | — | `46.16 mm`（有界） | — | — | `0 / 0` | 触发 `0.50 s` 丢线超时安全刹停（`x=0.736 m, v=0`），不盲跑发散 |

### 2.2 超声波毛刺抗扰 & 失回波（`NaN`）三级 Fail-Safe 状态机

| 故障注入项 | 朴素阈值方案（无滤波） | 本工程（5 帧中值 + 连续失效状态机） | 验证结论 |
| :--- | :---: | :---: | :--- |
| **连续 2 帧 `6 cm` 超声毛刺** | 触发 **`2` 次误急停** | **`0` 次误急停** | 5 帧中值窗完全剔除 2 帧群发尖峰 |
| **持续无回波（`NaN` 断线/盲区）** | 常见隐患：误判为无障碍继续全速 | **第 3 帧降速爬行（`0.075 m/s`）→ 第 20 帧（`1.0 s`）安全刹停（`0.0 m/s`）** | 彻底消除传感器松脱导致的盲区撞击风险 |
| **故障恢复（有效回波回归）** | 依赖人工复位 | **1 帧（`50 ms`）内平滑恢复巡航** | 满足现场实时恢复要求 |
| **红标停车锁存防抖 / 丢线超时** | 单帧抖动误解锁 / 无限盲跑 | **抗 2 帧连续 `False` 抖动（第 3 帧才解锁）；丢线 `0.40 s` 容错、`0.55 s` 强制刹停** | 兼顾交叉口短暂断线容错与安全兜底 |

### 2.3 二维稳定域扫描（UART 延迟 `50–200 ms` × 转向增益漂移 `0.55x–1.45x`）

- 在 **28 组** `延迟 × 增益` 网格扫描中，**`22 / 28` 组满足完赛且峰值误差 `≤ 40 mm`**。
- 全部 6 组失败点集中在 `0.55x–0.70x` 低增益区（尤其 `50–100 ms`），物理根因与运动学理论一致：当执行器转向能力被压至 `0.55 × 1.20 = 0.66 rad/s` 时，低于 `R_min = 0.26 m, v = 0.25 m/s` 所需最小角速度 `v/R_min = 0.96 rad/s`，此时必须靠降低线速度或触发丢线安全停机保护。

---

## 3. 全仓库分层自动化测试矩阵（已接入 GitHub Actions CI）

仓库测试按工具链与运行层级分为 4 层，各自独立计数、无重复夸大：

| 验证层级 | 入口命令 / 文件 | 用例 / 断言规模 | CI Job |
| :--- | :--- | :---: | :--- |
| **Python Pytest 全套（71 个 `def test_` 函数）** | `pytest tests/test_vision_pipeline.py tests/hil_protocol tests/test_fault_injection_sil.py` | **71 tests**（43 视觉流水线 + 18 CAN/UART 虚拟总线 SIL + 10 SIL 故障注入压测） | `vision-tests`, `hil-protocol-tests`, `sil-fault-injection` |
| **零依赖综合回归与产物审计** | `python3 tests/run_all_verification.py` | **28 项零依赖场景 + 闭环仿真 + 58 项工程产物审计**（STEP/DXF/PLY/URDF/BOM） | `verify` |
| **V2.0 STM32 可移植 C11 核心（ASan/UBSan）** | `firmware/stm32f4_freertos_can/tests/test_firmware_core.c` | **58 项 C11 断言** + Cortex-M4F ELF 交叉编译 | `stm32-firmware` |
| **Qt 6 上位机 + Linux 驱动 + KiCad 8 DRC** | `host_qt/smartcar_gcs` / `linux_driver/` / `hardware/` | 3 组 QTest + Linux `.ko`/`.dtbo` UAPI 自检 + **KiCad 8 铺铜后 0-Error DRC** | `qt-host`, `linux-driver`, `pcb-generate` |

---

## 4. 一键复现命令

```bash
# 1. 零依赖闭环仿真 + 故障注入压测断言（无需 matplotlib）
python3 sim/closed_loop_sim.py --verify
python3 sim/fault_injection_benchmark.py --verify

# 2. 重新渲染 4 联故障注入与稳定域曲线图（需 matplotlib + numpy）
python3 sim/fault_injection_benchmark.py --render

# 3. 运行 SIL 故障注入 Pytest 套件（10 用例）
pytest tests/test_fault_injection_sil.py -v
```
