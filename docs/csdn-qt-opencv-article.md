# 给 ROS 2 智能车加上 Qt 6 上位机与 OpenCV 视觉流水线：架构设计、三轮代码审查踩坑复盘与 7-Job CI 实践

> **开源仓库**：[https://github.com/cc1234-stacky/ros2-mobile-robot-handbook](https://github.com/cc1234-stacky/ros2-mobile-robot-handbook)（对应已合并至 `main` 的 PR #1，merge commit `a85ac3f`）
>
> **诚实口径前置声明**：本文涉及的 **Qt 6 地面站上位机**与重构后的 **OpenCV 视觉流水线**，目前均已在本地及 GitHub Actions CI 中通过协议向量、Linux 虚拟串口（`pty`）收发、UI 行为 QTest 与合成图像回归测试；但**尚未连接真实智能车硬件做实机联调**，文中的**合成数据评测仅用于校验算法逻辑与评测管线，绝不代表实车摄像头在真实光照与畸变下的实测精度**。所有已验证与未验证边界均会在文中如实说明。

---

## 一、项目背景：为什么要补这两块拼图？

`ros2-mobile-robot-handbook` 是一个从零搭起来的 ROS 2 Humble 智能循迹避障小车全栈开源工程。在 PR #1 之前，仓库已经跑通了以下主干：

- **自研双面主控 PCB 载板**（`SmartCar Carrier V1.0`，100 × 70 mm，KiCad 8 0-DRC，ATmega328P + TB6612FNG + 动力/逻辑分地单点桥接）
- **整车 19 件套 3D 装配总成与免支撑打印支架**（Build123d 参数化建模 + 1:1 映射的 ROS 2 REP-103 `URDF`）
- **自主下位机 C 固件**（`firmware/sensor_serial_bridge/sensor_serial_bridge.ino`，20 Hz 采集四路红外与 HC-SR04 超声、双向 XOR 串口协议、500 ms 通信看门狗、18 cm 锁存急停）
- **ROS 2 控制与感知节点**（串口桥接、多模态融合 PID、单目 3D 建图与 2D 闭环仿真）

但在实际开发与复盘过程中，暴露出两个很现实的工程短板：

1. **缺少独立于 ROS 2 的轻量上位机**：给下位机刷完固件想快速看一眼超声波形、测四路红外电平、推滑块试一下差速转向，每次都得拉起整套 Ubuntu + ROS 2 环境、敲 `ros2 topic echo` 和 `rqt`，对硬件 Bring-Up 极不友好。
2. **原视觉节点过于简陋且难以离线回归**：原来的 `vision_lane_detector.py` 把图像处理内联在 ROS 节点里，基本只做了简单灰度阈值求质心和“红像素占比 ≥ 5%”判断——没有透视梯形 ROI、没有阈值模式切换、没有轮廓形状筛选（遇阴影直接跑偏），也没有一套脱离 ROS 运行时的单测和离线评测工具。

于是 PR #1 定下两个清晰的目标：

- 新增 **独立 Qt 6 Widgets 地面站上位机**（`host_qt/smartcar_gcs/`），**刻意不纳入 ROS 2 `colcon` 功能包**，直接复用同一套 `$SENS` / `$VEL` 串口协议与 MCU 对话；
- 把 OpenCV 视觉处理抽离成纯 `cv2 + numpy`、零 ROS 依赖的 **`src/vision_cv_pipeline.py`**，补齐梯形 ROI、多模式二值化、Canny 诊断、轮廓判别、按行中心线拟合、HSV 红标与模板匹配兜底，并配套 `pytest` 回归套件与 `tools/vision_eval.py` 评测脚本。

---

## 二、Qt 6 上位机架构拆解（`host_qt/smartcar_gcs/`）

先看整体模块划分和数据流：

```mermaid
flowchart LR
    MCU["下位机 MCU / fake_mcu.py\n(UART 115200 8N1)"] -->|"$SENS 20 Hz"| WORKER["SerialWorker\n(独立 QThread + QSerialPort\n+ FrameSplitter)"]
    WORKER -->|"QueuedConnection\nSensTelemetry"| UI["MainWindow (UI 线程)"]
    UI -->|"QueuedConnection\nsendVel @ 20 Hz"| WORKER
    WORKER -->|"$VEL XOR 校验帧"| MCU
    UI --> SCENE["SceneMapView\n(QGraphicsView 2D 场景图)"]
    UI --> PLOT["TelemetryPlot\n(QPainter 15s 滚动曲线)"]
    UI <-->|"录制 / 同路径回放"| CSV["CsvRecorder\n(CSV 录制与定时回放)"]
```

整个工程基于 **C++17 + CMake + Qt 6（`Widgets` / `SerialPort` / `Test`）**，协议层被拆为静态库 `gcs_protocol`，方便主程序和单元测试共享，不产生任何重复实现。

### 2.1 串口线程模型：`moveToThread` 而非继承 `QThread`

Qt 串口开发最经典的误区就是直接继承 `QThread` 重写 `run()`，结果槽函数依然跑在主线程，或者跨线程直接操作 `QSerialPort` 触发告警。

本项目的做法是标准的 Worker-Object 模式：

- `SerialWorker` 继承自 `QObject`，在 `MainWindow` 构造时通过 `worker_->moveToThread(&workerThread_)` 移入独立线程；
- `QSerialPort` **不在构造函数里创建**，而是在工作线程执行的 `openPort()` 中 `new QSerialPort(this)`，保证串口对象的线程亲和性（Thread Affinity）严格属于工作线程，`readyRead` 和 `errorOccurred` 都在工作线程的事件循环里触发；
- UI 线程绝不直接碰串口指针，所有控制命令和遥测数据通过已注册元类型 `SensTelemetry`（`Q_DECLARE_METATYPE` + `qRegisterMetaType`）经 `Qt::QueuedConnection` 跨线程传递；
- 析构退出时，在 `~MainWindow()` 中先停掉 20 Hz 定时器，再通过 `Qt::BlockingQueuedConnection` 发送零速帧并调用 `flushAndClosePort()` 把缓冲区字节刷出，最后 `workerThread_.quit()` + `workerThread_.wait()`，彻底杜绝 `QThread: Destroyed while thread is still running`。

此外，工具栏的端口下拉框 `portBox_` 设为**可编辑模式**（`setEditable(true)`）：选中系统枚举到的串口时优先取 `currentData()`（纯净设备名），手动输入自定义路径（例如 Linux 下 `socat` 创建的虚拟串口 `/tmp/vcar1`）时回退到 `currentText().trimmed()`，并且刷新端口列表时保留用户手填的自定义路径。

### 2.2 `$SENS` / `$VEL` 协议层与流式分帧（`protocol.h/cpp`）

这套串口协议在仓库里有**三份实现**——MCU C++ 固件（`sensor_serial_bridge.ino`）、ROS 2 Python 桥接节点（`src/serial_bridge_node.py`）和 Qt 6 C++ 上位机（`protocol.cpp`）——但必须保持**字节级一致**：

| 帧类型 | 方向 | 格式 | 关键约束 |
| :--- | :---: | :--- | :--- |
| `$SENS` | MCU → Host（20 Hz） | `$SENS,<dist_cm>,<ir_4bit_mask>,<XX>\n` | `dist_cm = -1.0` 明确表示“无回波/无效”；有效区间 `[0, 500]` cm；掩码必须严格为 4 位 `0/1` |
| `$VEL` | Host → MCU | `$VEL,<lin_mps:.3f>,<ang_radps:.3f>,<XX>\n` | 线速度限幅 `[-1, 1]` m/s，角速度限幅 `[-3, 3]` rad/s；`NaN` / `Inf` 故障安全归零 |

其中 `<XX>` 是 `$` 之后到最后一个逗号之前 payload 的逐字节异或（XOR）校验，大写两位十六进制。例如 `encodeVelFrame(0.250, -0.450)` 精确输出 `"$VEL,0.250,-0.450,74\n"`。

为了让三端协议永不悄然漂移，Qt 的 `tests/tst_protocol.cpp` 直接复用了 `src/serial_bridge_node.py --self-test` 里的 **7 组标准测试向量**，再补充了串口字节流特有的 **4 组边界用例**（共 11 项）：

- 串口 `readyRead` 返回的是任意长度字节片段，可能出现**半包**（一帧拆成两次到达）、**粘包**（多帧粘在一次读取里）或**噪声无换行溢出**。
- `protocol::FrameSplitter` 维护一个带上限（`kMaxBufferBytes = 4096`）的内部缓冲：半包缓存等待拼接，粘包按 `\n` 逐行拆出，超长无换行垃圾流截断头部最旧数据并累计 `droppedBytes()`，下一个 `\n` 自动重同步。
- 校验失败或格式损坏的完整帧不会静默丢弃，而是发出 `frameRejected()` 信号，在状态栏实时显示 `rejected frames` 计数，联调时一眼就能看出是否存在串口干扰。

### 2.3 20 Hz `$VEL` 重发看门狗保活与原子急停

下位机固件自带硬安全机制：

- 超过 `500 ms` 未收到合法 `$VEL` 帧，触发**通信看门狗自动刹停**；
- 超声读数 `<= 18 cm` 触发**下位机本地锁存急停**（拒绝前进与原地转向并刹停，超声正常时允许倒车；若叠加连续无效 `>= 3` 帧则倒车钳位至 `[-0.08, 0] m/s` 且 `ang = 0`；需连续 3 帧有效读数 `>= 22 cm` 才解锁，且上位机无法越权解除）；
- 连续超声无效帧达到 3 帧触发对称限速爬行（`|lin| <= 0.08 m/s` 且 `ang = 0`，倒车不豁免）、达到 20 帧触发全方向本地停机（优先级高于急停锁存倒车）。

因此上位机在连接成功后，会启动一个 `50 ms`（20 Hz）的 `velTimer_` 周期重发当前滑块速度（与 ROS PID 节点同频），稳稳落在 500 ms 看门狗窗口内。点击 `STOP` 按钮时，先用 `QSignalBlocker` 同时屏蔽线速度与角速度两个滑块的 `valueChanged` 信号再清零，随后原子下发一帧 `$VEL,0.000,0.000`，之后 `velTimer_` 持续保活零速，确保小车稳稳停住。

### 2.4 `QPainter` 15 秒滚动曲线（`TelemetryPlot`）

底部的停靠窗口（`QDockWidget`）放置了自绘 `TelemetryPlot`：

- 使用 `std::deque<double>` 保存最近 `20 × 15 = 300` 个采样点（15 秒窗口，量程 `0 ~ 2.0 m`）；
- **无效读数绝不造假**：当收到 `distanceM < 0.0`（即 `-1.0` 无回波）时，主动闭合当前填充多边形并抬笔（`penDown = false`），在曲线上留下清晰断点，绝不连成一条误导人的直线，也绝不假装成 2.0 m 无障碍；
- 图中以虚线标出 `0.40 m`（琥珀色，近距预警蜂鸣阈值）与 `0.18 m`（红色，急停阈值），与固件蜂鸣器分段 1:1 对齐。

### 2.5 `QGraphicsView` 2D 实时场景图（`SceneMapView`）

主窗口中央是 `320 × 380` 逻辑坐标系的 `SceneMapView`，窗口缩放时通过 `fitInView(sceneRect(), Qt::KeepAspectRatio)` 保持等比不畸变：

- 底部绘制差速小车车体、左右轮和车头，车头前方横排 **4 颗红外循迹指示灯**（`bit3` 最左到 `bit0` 最右，触发黑线亮琥珀色）；
- 前方通道内绘制 `2.00 m / 1.00 m / 0.40 m / 0.18 m` 距离参考刻度线；
- 动态障碍条随测距实时上下移动，并按安全距离变色（`<= 0.18 m` 红、`<= 0.40 m` 橙、`> 0.40 m` 绿）；无回波时隐藏障碍条，顶部文字提示 `range invalid (no echo)`；
- 顶部距离标签与障碍条的纵向行程在几何坐标上严格隔离（`kHeaderY = 10.0`，2.0 m 对应障碍条 `y = 48.0`），`tst_host` 专门遍历了 `{2.0, 1.5, 0.40, 0.18, 0.0, -1.0}` 断言文字不越界、与障碍条零重叠。

### 2.6 CSV 录制回放与虚拟下位机联调

`CsvRecorder` 将每帧遥测按 `t_ms,distance_m,ir_mask` 写入本地 CSV；回放时通过 10 ms 定时器按原始时间戳发出 `replayFrame(SensTelemetry)`，**直接连到 `MainWindow::onTelemetry()`**——与真实串口走完全同一条 UI 渲染路径。

手头没有真实硬件时，可以用 Linux 虚拟串口对配合仓库自带的 `host_qt/smartcar_gcs/tools/fake_mcu.py`（正弦扫频障碍物 + 周期性 0.5 s 无效回波爆发 + 四路红外扫线 + `$VEL` 校验回显）完成完整桌面联调：

```bash
socat -d -d pty,raw,echo=0,link=/tmp/vcar0 pty,raw,echo=0,link=/tmp/vcar1
python3 host_qt/smartcar_gcs/tools/fake_mcu.py /tmp/vcar0
./build/smartcar_gcs   # 在 Port 输入框直接输入 /tmp/vcar1 @ 115200
```

---

## 三、OpenCV 视觉流水线设计（`src/vision_cv_pipeline.py`）

重构后的视觉模块采用“壳核分离”：

- `src/vision_lane_detector.py` 保留零外部依赖的 `VisionLaneProcessor`（继续服务零依赖 `--self-test`），而 live ROS 2 节点只负责 V4L2 MJPG 摄像头采集和 `/vision/lane_offset`、`/vision/target_flag` 话题发布；
- 所有 OpenCV 图像处理集中到纯 `cv2 + numpy` 的 `src/vision_cv_pipeline.py`。

完整处理流程如下：

```mermaid
flowchart TD
    IN["BGR 图像输入"] --> ROI["梯形 ROI 掩码\n(底部 40%, 上底半宽 0.22W, 下底全宽)"]
    IN --> RED["底部 ROI 切片 bgr_roi"]
    IN --> GRAY["灰度化 + 分辨率自适应高斯滤波"]
    GRAY --> BIN["反相二值化\n(fixed / otsu / adaptive) + 形态学开运算"]
    GRAY --> CANNY["Canny 边缘 (50/150)\n仅作诊断与 stage 拼图输出"]
    BIN -->|"与 ROI 相与统计 coverage"| COV{"覆盖率校验\nmin_cov ~ 0.45?"}
    COV -->|"过曝或全黑遮挡"| FB1["输出 confidence = 0.15\n触发控制层回退红外"]
    BIN -->|"水平 ROI 带(斜边裁切前)"| CNT["轮廓判别 _filter_lane_contours\n面积/水平条剔除/透视收窄/虚线对齐"]
    COV -->|"通过"| CNT
    CNT -->|"无有效车道轮廓"| FB2["输出 confidence = 0.15\n触发控制层回退红外"]
    CNT --> MERGE["碎片合并 _merge_lane_fragments\n主车道选优 + 虚线串联 + adaptive 双条带暗核验证"]
    MERGE --> FIT["按行中心线拟合 _fit_centreline_x\n下 60% 行中点最小二乘回归 -> 外推车底偏移 [-1, 1]"]
    RED --> HSV["HSV 双区间红标掩码\n(H: 0..10 / 170..180) + 轮廓面积/长宽比过滤"]
    HSV -->|"未命中且提供模板"| TPL["多尺度模板匹配兜底\nTM_CCOEFF_NORMED + 标准差守卫"]
```

### 3.1 梯形 ROI 与分辨率自适应缩放

地面赛道在单目 `-25°` 俯视镜头下呈现典型的近宽远窄透视。`trapezoid_roi_mask()` 截取画面底部 `40%`（`roi_top_ratio = 0.60`），上底半宽 `0.22 * W`、下底覆盖整个车头宽度，把左上和右上角落的墙面、桌腿和阴影挡在统计之外。

同时，滤波核尺寸、自适应阈值窗口、形态学核和轮廓宽度阈值全部通过 `_scaled_odd_kernel()` 和宽/高比例参数归一化，确保 `640×480` 与 `320×240` 分辨率下算法行为一致。

### 3.2 三种二值化模式与 Canny 诊断输出

`threshold_dark()` 支持通过 `CvPipelineParams(threshold_mode=...)` 切换三种策略：

- **`fixed`**（默认，阈值 `85`）：地板与黑胶带对比稳定时最快最稳；
- **`otsu`**：全局双峰自动阈值，适应整体明暗漂移；
- **`adaptive`**：`ADAPTIVE_THRESH_GAUSSIAN_C` 局部自适应阈值，在明暗梯度和阴影边界下更有韧性（但也引入了“宽线掏空”问题，下文第四节重点复盘）。

`cv2.Canny(gray, 50, 150)`（经典 3:1 滞后比）与主线并行计算。需要诚实说明的是，**Canny 结果目前仅存入 `stages["canny"]` 用于调试与 `eval_montage.png` 四联阶段可视化，不直接参与车道线偏移决策**。

### 3.3 轮廓判别、碎片合并与按行中心线回归

相比直接对二值图算全局质心，新流水线的核心改进在于**先判别再拟合**：

1. **轮廓筛选（`_filter_lane_contours`）**：
   - 丢弃面积 `< 1%` ROI 的噪点，以及与梯形 ROI 重叠 `< 25%` 的边缘杂物；
   - 通过 `cv2.minAreaRect` 算出长短边比与主轴倾角，直接拒掉接近水平的横条阴影（`aspect >= 1.5` 且倾角 `< 20°`）；
   - 放行两类真实车道：一是**细长型**（`aspect ∈ [1.8, 40.0]` 且纵向跨度 `>= 60%` ROI 高度）；二是**紧凑型近场车道**（同时触底与触 ROI 顶、跨度 `>= 75%` ROI 高度，且具备线性透视收窄、窄底部入口如 L 弯竖段，或明显中心偏移如急弯）；
   - 虚线赛道由 `_dashes_aligned()` 检查两段及以上短块是否共线（纵向不重叠、宽度比 `0.5~2.0`、斜率一致、沿斜率双向外推对齐且总跨度达标）；**孤立单个短块一律拒绝**，宁可输出低置信度 `0.15` 让上层 PID 自动切回四路贴地红外，也不拿阴影瞎猜方向。
2. **主车道选优与碎片合并（`_merge_lane_fragments`）**：用 `area / (1 + |x - cx| / cx)` 优先锁定最靠近车体正前方的车道，避免被相邻车道拐跑；再串联对齐的虚线段或合并自适应双边缘条。
3. **按行中点回归（`_fit_centreline_x`）**：逐行取合并后掩码的左右边界中点 `0.5 * (xmin + xmax)`，只取**下 60% 行段**做一次最小二乘拟合再外推到车底行 `h - 1`。这样设计有两个好处：遇到 90° L 型弯时，上方的横臂不会把车底偏移拉偏；遇到两条粗细略有差异的自适应边缘条时，取左右端点中点而非像素质心也能保持无偏。

### 3.4 红标识别：HSV 轮廓过滤 + 多尺度模板匹配兜底

旧版用“红色像素占比 ≥ 5%”检测停车标，遇到一条细长红反光带或零散红噪点很容易误刹。新版改为：

- **主路径（`detect_red_marker_hsv`）**：由于 OpenCV 中红色色相在 `0/180` 处回绕，采用双区间 `H∈[0,10]` 与 `H∈[170,180]`（`S≥110, V≥90`）求并集，开运算去噪后提取轮廓，仅保留面积 `≥ 0.5%` ROI 且外接矩形长宽比 `≤ 3.0` 的最大目标框；
- **兜底路径（`detect_template`）**：当 HSV 未命中且调用方提供了模板图时，在 `(0.8, 1.0, 1.2)` 三个尺度上运行 `TM_CCOEFF_NORMED`（阈值 `0.80`）。为防止纯色模板因方差趋零而在任意平坦区域算出 `1.0` 满分误报，前置了灰度标准差守卫 `template_min_std = 5.0`。需要说明：**当前 live ROS 节点尚未传入模板参数，该兜底路径目前仅在 `pytest` 中覆盖，尚未在真机启用**。

---

## 四、三轮代码审查修掉的典型坑

这次开发最值钱的经验，其实来自 PR #1 合并前经历的**三轮密集 Code Review**。很多代码“能跑通 happy path”，但一进边界测试就立刻原形毕露。挑四个最具代表性的坑复盘一下：

### 坑 1：串口对象在自身信号里“自毁”（UAF）+ `pty` 断链漏检

**踩坑现场**：第一版 `SerialWorker::onErrorOccurred()` 监听到 `QSerialPort::ResourceError`（比如热拔 USB 串口线）时，直接同步调用 `closePort()`，而 `closePort()` 里写的是 `delete port_`。问题在于，槽函数此刻正处于 `port_` 自己的 `QMetaObject::activate()` 调用栈内部，**同步 `delete` 信号发送者属于典型的 Use-After-Free（UAF）风险**。

此外审查还揪出三个连带隐患：

1. 在 Linux 虚拟串口（`pty`）或部分串口驱动中，对端断开触发的不是 `ResourceError`，而是 `ReadError` 或 `WriteError`，只监听 `ResourceError` 会让端口卡死在半开状态；
2. 如果在 `port_->open()` 之前就把 `errorOccurred` 连上，`open()` 失败时同步触发的错误信号会重入槽函数，造成重复报错甚至对从未打开的端口排队关闭；
3. 排队异步关闭本身存在竞态——如果关闭事件还在队列里，用户已经重新打开了新端口，旧的关闭回调就会误杀新连接。

**最终修复**（`host_qt/smartcar_gcs/src/serialworker.cpp`）：

```cpp
void SerialWorker::discardPort()
{
    if (!port_)
        return;
    ++portGeneration_;  // 代际号递增，使旧端口排队的异步关闭自动失效
    QSerialPort *port = port_;
    port_ = nullptr;
    // 绝不在此处同步 delete port：先断连、关口，再交给事件循环 deleteLater()
    disconnect(port, nullptr, this, nullptr);
    if (port->isOpen())
        port->close();
    port->deleteLater();
}

void SerialWorker::onErrorOccurred()
{
    if (!port_ || port_->error() == QSerialPort::NoError)
        return;
    const QString message = port_->errorString();
    if (port_->error() == QSerialPort::ResourceError
        || port_->error() == QSerialPort::ReadError
        || port_->error() == QSerialPort::WriteError) {
        const int generation = portGeneration_;
        QMetaObject::invokeMethod(
            this,
            [this, generation] {
                if (generation == portGeneration_)
                    closePort();
            },
            Qt::QueuedConnection);
    }
    emit portError(message);
}
```

并且 `openPort()` 严格等到 `port_->open(QIODevice::ReadWrite)` 返回成功之后再 `connect` 信号。我们在 `tst_host.cpp` 中直接用 Linux `posix_openpt` 创建真实 `pty` 对，写入 `$VEL` 后强行 `::close(master)`，验证 `portError` 与 `portClosed` 能自动触发、无崩溃，且紧接着还能干净地二次打开新串口。

---

### 坑 2：500 ms 看门狗导致“松手就刹停”+ 急停瞬间的残留转向帧

**踩坑现场**：第一版上位机只在滑块拖动触发 `valueChanged` 时发一帧 `$VEL`。结合下位机固件一算就露馅了——固件 `CMD_WATCHDOG_MS = 500UL`，用户把线速度拖到 `0.3 m/s` 松开鼠标，500 ms 后小车就会因为收不到续命帧而直接触发看门狗抱死！

加了 20 Hz 定时重发后，第二、三轮审查又挖出两个很隐蔽的时序坑：

1. **急停瞬间发“原地甩尾帧”**：`stopCar()` 最初直接写：
   ```cpp
   linearSlider_->setValue(0);
   angularSlider_->setValue(0);
   ```
   因为两个滑块都连着 `sendVelFromSliders()`，当车在弯道行驶 `(0.6, 2.0)` 时点下 `STOP`，第一行把线速度归零瞬间就会触发槽函数，抢先发出一帧 `$VEL,0.000,2.000`——先原地猛转一下再停！
2. **点击断开丢停车帧**：`toggleConnection()` 往异步队列里塞了 `sendVel(0, 0)` 后紧接着 `closePort()`，串口驱动缓冲区里的数据还没真正吐出去，端口就被关掉了，小车只能干等 500 ms 靠看门狗停下来。

**最终修复**：

- `stopCar()` 与断开清零统一使用 **`QSignalBlocker`** 包裹两个滑块，屏蔽中间态信号后再显式发送唯一一帧 `(0.0, 0.0)`；
- 断开连接与析构改为调用 `flushAndClosePort(150)`，在超时上限内循环调用 `waitForBytesWritten()` 把 `$VEL,0.000,0.000` 刷出后再关闭端口；
- `tst_host.cpp` 里的 `mainWindowPtyStopCarSendsOnlyZeroFrame` 直接在 `pty` 主端抓包断言：必须收到 `$VEL,0.000,0.000,`，且**绝对不能出现** `$VEL,0.000,1.800,`。

---

### 坑 3：阴影误检的三轮拉锯战

这一块是整个 OpenCV 流水线迭代最多、教训最深的地方，几乎把常见几何陷阱踩了个遍：

- **第 1 轮（面积大就赢 → 提高长宽比下限又误杀真车道）**：ROI 内落进一块 `160×160` 方形阴影时，面积比黑胶带大，直接把车道偏移拖到 `-0.998` 还给 `0.75` 高置信度。于是我们加了长宽比下限 `1.8`——结果测试立刻翻车：近宽远窄的透视梯形车道（底部宽 110~200 px，长宽比只有 `1.04~1.77`）以及 90° L 型弯道全被当成阴影拒掉了！
- **第 2 轮（梯形 ROI 裁切反手把方形阴影切成了“真车道”）**：放宽紧凑型透视车道规则后，新的反例出现了——把一块方形阴影放在画面左下角或右下角，先做 `bitwise_and(dark, roi_mask)` 再 `findContours`，**梯形 ROI 的斜边刚好把方形阴影斜着削成了一个“上窄下宽、触底的梯形”**！结果它完美骗过透视收窄检查，以 `-0.75` 偏移、`0.95` 高置信度误检。同时，两块上下叠放的水平阴影还会互相配对伪装成虚线；贴底的椭圆/拱形阴影因为下宽上窄，也骗过了单纯的 `bottom_width / top_width` 检查。
- **第 3 轮（全图找轮廓误伤延伸至顶部的长车道）**：改成在裁切前的全图找轮廓后，如果真实车道一直延伸到画面顶端 `y = 0`，ROI 以外的上半段面积过大，反过来把它的 ROI 重叠率拉低导致漏检。

**最终解法**：

1. **在水平 ROI 带 `mask[roi_y0:, :]`（梯形斜边裁切之前）提取轮廓**再把纵坐标偏移回全图——上半视野不会稀释真实车道的 ROI 占比，而底部角落的阴影也依然保持完整方形，不会被梯形斜边削成“假车道”；
2. 增加**水平条过滤**（主轴倾角 `< 20°` 直接剔除），解决横向阴影和双横条假虚线；
3. 对紧凑型透视车道增加**线性凸起度检验**（`taper_bulge = (mid_width - linear_mid) / (bottom_width - top_width) <= 0.15`），直线透视车道的中部宽度呈线性过渡，而椭圆/拱形阴影在中部明显外凸，一招区分开。

---

### 坑 4：`adaptive` 自适应阈值下的宽车道“双条带”偏置

**踩坑现场**：当开启 `threshold_mode="adaptive"`（高斯局部自适应阈值，640 px 下窗口 `block=51`）面对较宽黑线（`80 ~ 160 px`）时，会出现一个经典现象——**宽车道中间全部像素一样黑，局部均值约等于自身灰度，反相二值化后内部被“掏空”，只剩下左右两条细长的边缘条带**！

如果只拿面积最大的一条边缘去拟合中心线，测出来的中心就不是车道中心，而是其中一条边的位置。实测在 `80 / 120 / 160 px` 宽度下，系统性偏置分别高达 **`0.105 / 0.167 / 0.230`**。

而修复时又踩进两个子坑：

1. 如果粗暴地“把距离近的细长轮廓都合并”，遇到**两条独立的平行细线**时就会把它们合成一条宽线，算出错误的居中偏移；
2. 当宽车道偏心（如 `xc = 480`，真实偏移 `+0.50`）时，外侧边缘条带刚好压在梯形 ROI 边界上，重叠度 `< 25%` 被前置过滤踢出，只剩内侧一条边缘，偏移直接偏成 `+0.27`。

**最终解法**：

- 新增 `_collect_adaptive_strip_candidates()`，把虽然重叠度不足 25% 但仍触碰 ROI 边界的细长条作为候选伴侣保留下来；
- 核心判别函数 **`_is_dark_interior_pair()` 回到原始灰度图 `gray` 做物理验真**：逐行采样两条细条之间的缝隙像素中值 `gap_med`、条带像素中值 `strip_med` 与两侧外围地板中值 `outer_med`：
  - 如果中间缝隙同样是暗的（`gap_med <= strip_med + 0.35 * (outer_med - strip_med)` 且对比度 `>= 20`），说明它们属于**同一条宽黑线的左右边缘**，予以合并；
  - 如果中间是亮地板，说明是**两条独立的平行细线**，坚决不合并！
- 配合逐行左右边界中点 `0.5 * (xmin + xmax)` 拟合，居中与偏心宽车道在 `adaptive` 模式下偏移误差全部压回 `< 0.05`。

> **顺带一提的两个隐蔽小坑**：审查还修掉了 `colcon` 安装布局下的 `sys.path` 问题（`smartcar_bringup/entrypoints.py` 加载 `share/smartcar_bringup/src/vision_lane_detector.py` 时，直接运行 `python3 src/...` 不会暴露，但在 `ros2 run` 下会报 `ModuleNotFoundError: No module named 'vision_cv_pipeline'`，通过在加载前注入 `src_dir` 并写子进程模拟安装目录的单测彻底封堵）；以及前文提到的纯色模板在 `TM_CCOEFF_NORMED` 下退化出 `1.0` 误报的问题。

---

## 五、全栈 7-Job GitHub Actions CI 流水线

PR #1 合并后，`.github/workflows/ci.yml` 从原来的 5 个 job 扩充到了覆盖硬件、固件、ROS 2、Qt C++ 上位机和 OpenCV 视觉的 **7 个并行自动化 job**：

| 序号 | Job ID | 运行环境 | 验证内容 |
| :---: | :--- | :--- | :--- |
| 1 | `verify` | `ubuntu-latest` / Py3.11 | 零依赖全量回归套件 `tests/run_all_verification.py`（控制/旧版视觉/串口协议/2D 闭环仿真/单目 3D 建图共 28 项单测 + 58 项工程产物/URDF/BOM/STEP/DXF 审计） |
| 2 | `static-checks` | `ubuntu-latest` / Py3.11 | 全仓库 Python 源码 `py_compile` 语法检查 + `robot_params.yaml` / `smartcar.urdf` / `package.xml` 解析校验 |
| 3 | `firmware` | `ubuntu-latest` | `arduino-cli` 安装 `arduino:avr` 工具链，真实编译 `sensor_serial_bridge.ino`（ATmega328P Nano） |
| 4 | `ros2-build` | `ros:humble-ros-base` 容器 | 执行标准 `colcon build --packages-select smartcar_bringup` |
| 5 | `pcb-generate` | `ubuntu-24.04` | 重跑 `generate_smartcar_pcb.py` 做 SHA-256 可复现校验、检查嘉立创导入 ZIP 与预览图、用 KiCad 8 `ZONE_FILLER` 铺铜后运行 `kicad-cli pcb drc`（0 error / 0 unconnected） |
| 6 | **`qt-host`** *(新增)* | `ubuntu-24.04` | 安装 Qt 6 开发包，CMake Release 编译 `smartcar_gcs`，`QT_QPA_PLATFORM=offscreen` 下执行 `ctest`（`tst_protocol` 11 项 + `tst_host` 9 项含真实 Linux `pty` 收发/急停/断链恢复测试） |
| 7 | **`vision-tests`** *(新增)* | `ubuntu-latest` / Py3.11 | 安装 `opencv-python-headless` + `numpy` + `pytest`，跑完 `tests/test_vision_pipeline.py`（43 个测试函数 / 66 个参数化合成帧用例），并执行 `tools/vision_eval.py --synthetic` 做门禁校验（`offset_mae <= 0.03`、`precision == 1.0`、`recall == 1.0`） |

值得一提的是 `qt-host` 的 `offscreen` 策略：无需起 `xvfb` 或桌面环境，就能在纯命令行云端容器里跑完 `MainWindow`、`SceneMapView` 布局碰撞检测和真实 `pty` 串口线程测试，每次提交都能守住多线程和 UI 回归底线。

---

## 六、诚实口径：当前已验证 vs 未验证清单

写技术博客最怕把“仿真通过”说成“实车稳如老狗”。这里把当前仓库（`main` 分支 `a85ac3f`）的真实状态列一张透明清单：

| 模块 | 当前已验证（有 CI / 单测兜底） | 尚未验证（明确 TODO） |
| :--- | :--- | :--- |
| **Qt 6 上位机（`smartcar_gcs`）** | 协议 11 项向量与流式分帧；`SerialWorker` 失败重入与 Linux `pty` `$SENS`/`$VEL` 收发、flush 关口、对端断开自动恢复；可编辑串口框、`QSignalBlocker` 原子急停、`SceneMapView` 防越界/防重叠 | **尚未连接真实小车 USB-串口做实机联调**；`fake_mcu.py` 与 CSV 录制/回放尚未纳入 CI 自动化测试；尚无真机联调录屏 GIF |
| **OpenCV 视觉流水线（`vision_cv_pipeline.py`）** | 43 个测试函数（66 个参数化合成用例），覆盖梯形 ROI、三种二值化、各类阴影对抗、L 弯/虚线/透视车道、`320×240` 缩放、HSV 红标与模板零方差守卫、`colcon` 入口导入；`vision_eval.py --synthetic` 管线门禁 | **合成数据不代表真实摄像头精度**；`tests/data/vision/` 尚无实车采集帧与 `labels.csv`；模板匹配兜底尚未在 live ROS 节点中启用 |

### 无硬件本地快速复现

如果你也想在自己的 Ubuntu 机器上拉下来跑一遍（完全不需要买车或接摄像头）：

```bash
git clone https://github.com/cc1234-stacky/ros2-mobile-robot-handbook.git
cd ros2-mobile-robot-handbook

# 1. 运行零依赖全量回归套件
python3 tests/run_all_verification.py

# 2. 编译并运行 Qt 6 上位机测试（Ubuntu 24.04）
sudo apt install qt6-base-dev libqt6serialport6-dev cmake g++
cd host_qt/smartcar_gcs
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
QT_QPA_PLATFORM=offscreen ctest --test-dir build --output-on-failure

# 3. 运行 OpenCV 视觉流水线测试与合成评测冒烟
cd ../..
pip install opencv-python-headless numpy pytest
python3 -m pytest tests/test_vision_pipeline.py -v
python3 tools/vision_eval.py --synthetic
```

### 下一步真机验证计划

1. **Qt 6 上位机实车联调**：连上烧录 `sensor_serial_bridge.ino` 的自研 PCB 载板，验证真实 USB-串口 20 Hz 遥测、滑块操控、18 cm 锁存急停与断线拔插重连，并补录 CSV 样本和演示 GIF；
2. **实车视觉数据集与真实精度评测**：按 `tests/data/vision/README.md` 用车载 USB 摄像头采集 60–100 帧涵盖强光、阴影、虚线、弯道的 `320×240` 真实图像，手工标注 `labels.csv` 后运行 `python3 tools/vision_eval.py`，拿到真正可信的实机偏移 MAE、红标 Precision/Recall 与单帧耗时。

---

## 结语

回头看这次迭代，最耗时间的往往不是把第一个能跑的 Demo 写出来，而是三轮 Code Review 里把那些藏在多线程信号时序、串口半包、看门狗边界和阴影几何里的坑一个个挖出来、写成自动化回归测试锁死在 CI 里。

如果你也在做 ROS 2 移动机器人、Qt 串口上位机或者传统 OpenCV 巡线避障，欢迎去仓库翻看完整源码，也欢迎提 Issue 或 PR 交流讨论：

- **GitHub 仓库地址**：[https://github.com/cc1234-stacky/ros2-mobile-robot-handbook](https://github.com/cc1234-stacky/ros2-mobile-robot-handbook)
- **Qt 6 上位机目录**：`host_qt/smartcar_gcs/`
- **OpenCV 视觉流水线**：`src/vision_cv_pipeline.py`、`tests/test_vision_pipeline.py`、`tools/vision_eval.py`
